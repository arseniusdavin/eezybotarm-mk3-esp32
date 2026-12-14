# EEZYbotARM MK3

ESP32 control code for one specific robot arm, the 3D-printed EEZYbotARM MK3. Its three main joints use stepper motors, and only the claw uses a servo.

I did not design the arm: the EEZYbotARM is an existing open design. This repo only contains the control code. For smaller arms that use servos in every joint, see my arduino-servo-arms project.

| Sketch | Control |
|---|---|
| `position_control` | Each knob sets the position of a joint |
| `jog_control` | Centre the knob to stop, turn it to keep the joint moving |
| `web_joystick` | Phone joystick over WiFi. Moves two motors directly and does not calculate the arm's position (no inverse kinematics) |

## Parts for the knob versions

- ESP32 DevKit
- 3x 28BYJ-48 stepper motors with ULN2003 drivers
- 1x SG90 or MG90S servo for the claw
- 4x 10k potentiometers
- 5V 2-3A supply for the motors and servo

Libraries: **AccelStepper**, **ESP32Servo**. The web version needs no extra libraries.

Pin assignments and calibration values are at the top of each sketch.

## WiFi settings

In the sketch folder, copy `secrets.example.h` to `secrets.h` and fill in your own values. Git ignores `secrets.h`, so your passwords stay on your computer.

## Status

I cleaned up the code for this repo. This version compiles, but it has not been tested on the real hardware since then.

## License

MIT. See [LICENSE](LICENSE).
