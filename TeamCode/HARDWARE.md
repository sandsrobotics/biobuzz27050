# Current Robot Configuration Notes

Use the saved Driver Station Robot Configuration named `2025_LK_SpinTake`.

| Device | Control Hub connection | Robot Configuration name |
| --- | --- | --- |
| Drive motor, port 0 | Motor port 0 | `motor0` |
| Drive motor, port 1 | Motor port 1 | `motor1` |
| Drive motor, port 2 | Motor port 2 | `motor2` |
| Drive motor, port 3 | Motor port 3 | `motor3` |
| Built-in IMU | I2C bus 0 | Control Hub IMU; not the Pinpoint |
| Color sensor | I2C bus 1, port 0 | `color` |
| goBILDA Pinpoint Odometry Computer | I2C bus 2, port 0 | `odo` |

All four drive motors are goBILDA 5202/3/4 series. The code currently assumes port 0 is front-left, port 1 front-right, port 2 back-left, and port 3 back-right. Confirm this physical mapping using the Mecanum Tuner before enabling any path OpMode.

Pedro reads the Pinpoint under the HardwareMap name `odo`. The provided tuner output specifies goBILDA Four Bar pods, both encoder directions `FORWARD`, and X/Y offsets of 0 inches. Verify the physical pod type and confirm that the zero offsets are genuinely the completed tuner result. The color sensor is documented for later use and is not required by Pedro localization.
