# Swan control — ESP32-S3 (swan-head-check-12)

Open SwanControl.ino in Arduino IDE. Keep SwanPage.h in the same SwanControl folder. Install esp32 by Espressif Systems version 3.x and select your actual ESP32-S3 board. Install ESP32Servo using Library Manager. The prior ESP32Servo driver is restored; explicit LEDC output code is removed. Use native USB; enable USB CDC On Boot for optional USB startup messages at 115200. No UART0 is started because GPIO43/44 control servos.

## Connect

Upload, restart, join **Swan-Control** (password **12345678**), and open **http://192.168.4.1**. The sketch uses AP-only Wi-Fi like the successful diagnostic; it does not attempt a home-network connection. The control page starts before servo initialization. Servos initialize individually after ten seconds. Motor startup remains enabled.

## Auto behavior

- Startup/Idle/rest: GPIO39–43 at 180°, GPIO44 at 0°. No idle animation.
- Three consecutive valid readings at 2–50 cm inclusive: Interacting, tails target 90° and head targets 30° (about 0.3 seconds).
- A valid reading above 50 cm immediately clears attention and starts return to rest. A missing/invalid echo retains the five-second timeout after the last confirmed nearby detection.
- Movements approach targets at 45°/second. Return starts on the next update after an above-threshold reading; physical travel still takes time (about two seconds from 90° to rest).
- Happy: tails loop together between 90° and 180°, head holds its current commanded angle. Angry: tails 0°, head 30° (curled upward). Sad: tails 180°, head 0° (known lowered/rest positions; currently the same pose as Idle).
- Manual emotion selections override the sensor until Sensor / Auto is pressed. Reloading the page does not move the swan.

## Wiring

GPIO39–43: original five tail servos, in their original order. GPIO44: head. HC-SR04 Trig: GPIO5. Echo: GPIO6 through a divider. These are GPIO numbers, not header positions.

For a standard 5 V HC-SR04, connect Echo through a 10 kΩ resistor to GPIO6, with another 10 kΩ resistor from GPIO6 to ground. Connect sensor VCC to 5 V and GND to common ground. Never connect 5 V Echo directly to an ESP32 input.

Power servos from a separate regulated supply rated for their voltage and combined stall current. Connect grounds together. Do not power six servos from the ESP32 3.3 V pin. Pulse range remains 544–2400 µs, inherited from the hand sketch; confirm mechanical endpoints with loose or disconnected tendons before loaded testing.

## Diagnostics

http://192.168.4.1/diagnostics reports firmware version, uptime, AP startup result, and servo initialization count. If problems appear after servo initialization, set ENABLE_MOTORS=false and upload to isolate servo startup. The ten-second delay is SERVO_START_DELAY_MS.

Source/package checks passed. Compilation and hardware testing remain unverified here because the local ESP32 compiler previously failed to launch with a Windows DLL relocation error. The user confirmed the separate Wi-Fi-only diagnostic worked on their board.

Head correction: GPIO44 rests at 0°. Sad now uses the known lowered/rest positions: tails 180°, head 0°, because the user observed tails 0° and head 45° raising the mechanism. Sad currently matches Idle physically. Head outputs are capped at 90°. Diagnostics reports headTargetDeg, headCommandDeg, and tailTargetDeg. Manual emotions still override the sensor; select Sensor / Auto when testing distance behavior.

UI: white/pearl swan styling, swan emblem and a mirrored pair of feathered wings beneath the controls. SVG drawings are embedded, with no external image/font requests. Angry replaces Upset throughout the UI and mode API (`value=angry`).

Happy tail loop: all five tail servos move together at 45°/second, reaching 90° and then 180° repeatedly (about four seconds for a full cycle after entering the range). Changing modes stops the loop and uses the selected pose. No blocking movement delays are added.


Head update: Interacting and Angry head targets remain 30°. Happy holds the head's commanded angle from the moment it is selected. The prior ESP32Servo driver is restored after the user reported worse head behavior with explicit LEDC channels. No signal-path fix is confirmed until tested on hardware.

The UI now has head-only checks for 0° and 30°. These freeze each tail at its last commanded angle and suspend the sensor/Happy loop. Select any expression or Sensor / Auto to leave the check. If tails move during a head-only check, inspect the signal routing or servo driver; if the head moves while tails animate despite constant head commands, inspect the actual head signal and supply voltage under load. GPIO44 must have its own signal connection. Servo power must share ground with the ESP32.

Diagnostics firmware: swan-head-check-12. headPin=44; headCheckActive identifies the test; headTargetDeg/headCommandDeg/headLastPulseUs describe the software command. readMicroseconds is the library's stored value, not an electrical measurement. Use a scope/logic analyzer to verify the signal at the head servo if movement still couples to the tail. A stored constant command cannot rule out power or wiring faults.

Validation for head-check-12: JavaScript syntax and mocked requests passed for Head 0°, Head 30°, and return to Auto. Source checks confirmed restored driver and 30° Interacting/Angry targets. A fresh firmware compile produced no result and was stopped; compile and physical behavior are unverified.
