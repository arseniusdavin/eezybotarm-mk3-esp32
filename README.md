# EEZYbotARM MK3

ESP32 control code for the EEZYbotARM MK3, a 3D-printed robot arm. The arm itself is an existing open design; this folder only contains control code.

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

## License

MIT. See [LICENSE](LICENSE).
