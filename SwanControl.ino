#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>
#include <math.h>
#include <esp_system.h>
#include "SwanPage.h"

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Select an ESP32-S3 board target."
#endif

// GPIO numbers, not physical header positions. GPIO43/44 are reserved for
// servos: do not start UART0/Serial0 on those pins. Use native USB for upload.
constexpr int SERVO_PINS[6] = {39, 40, 41, 42, 43, 44};
constexpr int HEAD_INDEX = 5; // GPIO44, independent of the five tail servos.
constexpr int HEAD_REST_DEG = 0;
constexpr int HEAD_MAX_DEG = 90; // Defined head poses stay in the calibrated 0–90 range.
// Set false to isolate Wi-Fi startup without initializing servo hardware.
constexpr bool ENABLE_MOTORS = true;
constexpr uint32_t SERVO_START_DELAY_MS = 10000;
constexpr int TRIG_PIN = 5;
constexpr int ECHO_PIN = 6; // HC-SR04: connect ONLY through a voltage divider.
constexpr float DETECT_CM = 50.0f;
constexpr uint32_t ABSENCE_MS = 5000;
constexpr uint32_t SAMPLE_MS = 100;
constexpr uint32_t ECHO_TIMEOUT_US = 25000;
// Retains the previous hand sketch's pulse range; calibrate for your servos.
constexpr int SERVO_MIN_US = 544;
constexpr int SERVO_MAX_US = 2400;
constexpr float SPEED_DEG_PER_SEC = 45.0f;
const char* AP_SSID = "Swan-Control";
const char* AP_PASSWORD = "12345678";

enum class Mode { AUTO, HAPPY, ANGRY, SAD };
enum class Pose { IDLE, INTERACTING, HAPPY, ANGRY, SAD };
Mode mode = Mode::AUTO;
Pose pose = Pose::IDLE;
Servo servos[6];
bool headTestActive = false;
float currentAngle[6] = {180,180,180,180,180,HEAD_REST_DEG};
float targetAngle[6] = {180,180,180,180,180,HEAD_REST_DEG};
int lastWritten[6] = {-1,-1,-1,-1,-1,-1};
bool servoOK[6] = {};
bool sensorValid = false;
float distanceCm = 0;
bool haveSeenSomeone = false;
uint8_t nearSamples = 0;
constexpr uint8_t REQUIRED_NEAR_SAMPLES = 3;
uint32_t lastSeen = 0, lastSample = 0, lastMotion = 0;
bool apReady = false;
uint32_t apRetryAt = 0, serverStartedAt = 0;
uint32_t lastServoAttach = 0;
int nextServo = 0;
const char* FIRMWARE_VERSION = "swan-head-check-12";
WebServer server(80);

const char* poseName() {
  switch (pose) {
    case Pose::IDLE: return "Idle";
    case Pose::INTERACTING: return "Interacting";
    case Pose::HAPPY: return "Happy";
    case Pose::ANGRY: return "Angry";
    case Pose::SAD: return "Sad";
  }
  return "Unknown";
}

void enterPose(Pose next, uint32_t now) {
  headTestActive = false;
  pose = next;
  // Tail and head use separate rest angles; never copy the tail angle to GPIO44.
  float tail = 180, head = HEAD_REST_DEG;
  switch (next) {
    case Pose::IDLE: tail = 180; head = HEAD_REST_DEG; break;
    case Pose::INTERACTING: tail = 90; head = 30; break;
    case Pose::HAPPY: tail = 90; head = currentAngle[HEAD_INDEX]; break;
    case Pose::ANGRY: tail = 0; head = 30; break;
    case Pose::SAD: tail = 180; head = HEAD_REST_DEG; break; // Known lowered positions on this mechanism.
  }
  for (int i=0; i<5; ++i) targetAngle[i] = tail;
  targetAngle[HEAD_INDEX] = constrain(head, 0.0f, (float)HEAD_MAX_DEG);
}

void sampleSensor(uint32_t now) {
  if (now - lastSample < SAMPLE_MS) return;
  lastSample = now;
  digitalWrite(TRIG_PIN, LOW); delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  // Bounded wait: a disconnected sensor cannot stall the controller indefinitely.
  unsigned long pulse = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  distanceCm = pulse * 0.0343f / 2.0f;
  sensorValid = pulse != 0 && distanceCm >= 2 && distanceCm <= 400;
  if (sensorValid && distanceCm <= DETECT_CM) {
    // Require three consecutive nearby readings to reject a single stray echo.
    if (nearSamples < REQUIRED_NEAR_SAMPLES) ++nearSamples;
    if (haveSeenSomeone || nearSamples >= REQUIRED_NEAR_SAMPLES) {
      lastSeen = millis();
      haveSeenSomeone = true;
    }
  } else {
    nearSamples = 0;
    // A real distance above the threshold overrides the old five-second latch.
    // Missing/invalid echoes retain the five-second grace period.
    if (sensorValid && distanceCm > DETECT_CM) haveSeenSomeone = false;
  }
}

void updateBehavior(uint32_t now) {
  if (headTestActive) return; // Hold the tails fixed during independent head checks.
  if (mode == Mode::AUTO) {
    bool present = haveSeenSomeone && now - lastSeen < ABSENCE_MS;
    Pose desired = present ? Pose::INTERACTING : Pose::IDLE;
    if (pose != desired) enterPose(desired, now);
  }
  if (pose == Pose::HAPPY) {
    // Reverse only after all five feathers reach their endpoint, so both
    // 90 and 180 degrees are reached even if the sensor/web loop takes time.
    bool atEndpoint = true;
    for (int i = 0; i < 5; ++i) {
      if (fabsf(currentAngle[i] - targetAngle[i]) > 0.1f) atEndpoint = false;
    }
    if (atEndpoint) {
      float nextTail = targetAngle[0] < 135.0f ? 180.0f : 90.0f;
      for (int i = 0; i < 5; ++i) targetAngle[i] = nextTail;
    }
  }
  // Idle holds the full rest pose without head motion or tail ripples.
}

void updateServos(uint32_t now) {
  uint32_t dt = now - lastMotion;
  if (dt < 20) return;
  lastMotion = now;
  float step = SPEED_DEG_PER_SEC * min(dt, (uint32_t)100) / 1000.0f;
  for (int i=0; i<6; ++i) {
    float difference = targetAngle[i] - currentAngle[i];
    if (fabsf(difference) <= step) currentAngle[i] = targetAngle[i];
    else currentAngle[i] += difference > 0 ? step : -step;
    int angle = constrain((int)lroundf(currentAngle[i]), 0,
                          i == HEAD_INDEX ? HEAD_MAX_DEG : 180);
    if (servoOK[i] && angle != lastWritten[i]) {
      servos[i].write(angle);
      lastWritten[i] = angle;
    }
    // PWM remains active between writes to maintain holding torque.
  }
}



// Only native USB CDC diagnostics; never initialize UART0 on servo pins 43/44.
void bootLog(const char* text) {
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.println(text);
#endif
}

bool startAccessPoint() {
  apRetryAt = millis();
  // Explicitly visible SSID, channel 1, up to four clients.
  bool started = WiFi.softAP(AP_SSID, AP_PASSWORD, 1, 0, 4);
  apReady = started;
  bootLog(started ? "Swan-Control AP started: http://192.168.4.1"
                  : "AP start failed; retrying in five seconds");
  return started;
}

void initializeNextServo(uint32_t now) {
  if (!ENABLE_MOTORS || !apReady || nextServo >= 6 ||
      now - serverStartedAt < SERVO_START_DELAY_MS ||
      now - lastServoAttach < 300) return;
  lastServoAttach = now;
  int i = nextServo++;
  bootLog("Initializing next servo");
  servos[i].setPeriodHertz(50);
  servos[i].attach(SERVO_PINS[i], SERVO_MIN_US, SERVO_MAX_US);
  servoOK[i] = servos[i].attached();
  if (servoOK[i]) {
    servos[i].write((int)currentAngle[i]);
    lastWritten[i] = (int)currentAngle[i];
  }
  bootLog(servoOK[i] ? "Servo ready" : "Servo attach failed");
}

void setup() {
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.begin(115200); // Native USB only; do not wait for a serial monitor.
#endif
  bootLog("swan-head-check-12 boot: starting Wi-Fi BEFORE servos");
  // AP-only network startup, as in the successful Wi-Fi-only diagnostic.
  WiFi.setHostname("swan");
  bool modeReady = WiFi.mode(WIFI_AP);
  bootLog(modeReady ? "Wi-Fi AP-only mode ready" : "Wi-Fi mode initialization failed");
  startAccessPoint();
  WiFi.setSleep(false);
  pinMode(TRIG_PIN, OUTPUT); digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  randomSeed(esp_random());
  enterPose(Pose::IDLE, millis());
  lastMotion = millis();
  server.on("/", HTTP_GET, [](){ server.send_P(200, "text/html", PAGE); });
  server.on("/status", HTTP_GET, [](){
    bool fault = false;
    for (int i=0; i<6; ++i) fault |= !servoOK[i];
    String json = "{\"pose\":\"";
    json += headTestActive ? "Head check" : poseName();
    json += "\",\"control\":\"";
    json += (!headTestActive && mode == Mode::AUTO) ? "Sensor" : "User";
    json += "\",\"distanceCm\":";
    json += sensorValid ? String(distanceCm,1) : String("null");
    json += ",\"servoFault\":";
    json += fault ? "true}" : "false}";
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", json);
  });
  server.on("/head-check", HTTP_POST, [](){
    String value = server.arg("value");
    if (value != "0" && value != "30") {
      server.send(400, "text/plain", "Head check accepts 0 or 30 degrees"); return;
    }
    if (!servoOK[HEAD_INDEX] || nextServo < 6) {
      server.send(503, "text/plain", "Wait for servo startup or check initialization"); return;
    }
    headTestActive = true;
    // Freeze each tail at its own last command, never copy a head/tail angle.
    for (int i = 0; i < 5; ++i) {
      targetAngle[i] = currentAngle[i] = lastWritten[i] >= 0 ? lastWritten[i] : currentAngle[i];
    }
    targetAngle[HEAD_INDEX] = value.toInt();
    server.send(200, "text/plain", "Head-only check started");
  });
  server.on("/mode", HTTP_POST, [](){
    String value = server.arg("value");
    uint32_t now = millis();
    if (value == "auto") {
      // A fresh reading is required when returning from a manual emotion.
      if (mode != Mode::AUTO || headTestActive) {
        mode = Mode::AUTO; haveSeenSomeone = false; nearSamples = 0;
        enterPose(Pose::IDLE, now);
      }
    } else if (value == "happy") { mode = Mode::HAPPY; enterPose(Pose::HAPPY, now); }
    else if (value == "angry") { mode = Mode::ANGRY; enterPose(Pose::ANGRY, now); }
    else if (value == "sad") { mode = Mode::SAD; enterPose(Pose::SAD, now); }
    else { server.send(400, "text/plain", "Unknown mode"); return; }
    server.send(200, "text/plain", "OK");
  });
  server.on("/diagnostics", HTTP_GET, [](){
    String json = "{\"firmware\":\"";
    json += FIRMWARE_VERSION;
    json += "\",\"apStarted\":";
    json += apReady ? "true" : "false";
    json += ",\"apIP\":\"" + WiFi.softAPIP().toString();
    json += "\",\"uptimeMs\":" + String(millis());
    json += ",\"resetReason\":" + String((int)esp_reset_reason());
    json += ",\"servosAttempted\":" + String(nextServo);
    json += ",\"tailTargetDeg\":" + String(targetAngle[0], 0);
    json += ",\"headPin\":44,\"headCheckActive\":";
    json += headTestActive ? "true" : "false";
    json += ",\"headTargetDeg\":" + String(targetAngle[HEAD_INDEX], 0);
    json += ",\"headCommandDeg\":" + String(lastWritten[HEAD_INDEX]);
    json += ",\"headLastPulseUs\":" + String(servos[HEAD_INDEX].readMicroseconds());
    json += ",\"motorsEnabled\":";
    json += ENABLE_MOTORS ? "true}" : "false}";
    server.sendHeader("Cache-Control", "no-store");
    server.send(200, "application/json", json);
  });
  server.onNotFound([](){server.send(404,"text/plain","Not found");});
  server.begin();
  serverStartedAt = millis();
  bootLog("Web controls ready; servo startup delayed ten seconds");
}

void loop() {
  server.handleClient();
  if (!apReady && millis() - apRetryAt >= 5000) {
    WiFi.mode(WIFI_AP);
    startAccessPoint();
  }
  initializeNextServo(millis());
  sampleSensor(millis());
  uint32_t now = millis();
  updateBehavior(now);
  updateServos(now);
  delay(1);
}

