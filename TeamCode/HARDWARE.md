# Current Robot Configuration Notes

Use the saved Driver Station Robot Configuration named `2025_LK_SpinTake`.

| Device | Control Hub connection | Robot Configuration name |
| --- | --- | --- |
| Drive motor, port 0 | Motor port 0 | `motor0` |
| Drive motor, port 1 | Motor port 1 | `motor1` |
| Drive motor, port 2 | Motor port 2 | `motor2` |
| Drive motor, port 3 | Motor port 3 | `motor3` |
| Launcher motor 1 | Expansion Hub motor port | `motor0B` |
| Launcher motor 2 | Expansion Hub motor port | `motor1B` |
| Intake motor 1 | Expansion Hub motor port | `motor2B` |
| Intake motor 2 | Expansion Hub motor port | `motor3B` |
| Built-in IMU | I2C bus 0 | Control Hub IMU; not the Pinpoint |
| Color sensor | I2C bus 1, port 0 | `color` |
| goBILDA Pinpoint Odometry Computer | I2C bus 2, port 0 | `odo` |

All four drive motors are goBILDA 5202/3/4 series. The code currently assumes port 0 is front-left, port 1 front-right, port 2 back-left, and port 3 back-right. Confirm this physical mapping using the Mecanum Tuner before enabling any path OpMode.

Autonomous and teleop use `motor0B` + `motor1B` together as the launcher pair and `motor2B` + `motor3B` together as the intake/feeder pair. Teleop collection uses power control and teleop feeding uses encoder velocity at 1000 RPM. Teleop launcher targets are 1650 RPM nearby and 1750 RPM from the far corner, selected from fresh Limelight tag distance when available. Autonomous keeps its existing launcher and feeder settings. Confirm each device name, physical mechanism, and safe direction with the robot raised before running; the teleop RPM values still need physical shot calibration.

Pedro reads the Pinpoint under the HardwareMap name `odo`. `pedro/Constants.java` now uses the previous Team2 AutoTune record: goBILDA 4-bar pods, forward X/Y encoder directions, and offsets (0.776, -0.609) inches. It also restores the recorded Foresight tuning and caps path motion at 60 in/s, 35 in/s² acceleration, and 45 in/s² deceleration. Keep these settings matched to the actual installed pod model and mounting; the older swing-arm/reversed values were from a different provisional configuration. The color sensor is not part of Pedro localization.

## Separate chassis currently being tested

The `BioBuzz Chassis Only: Red/Blue` test OpModes reuse the exact BioBuzz route and drive motor map, but use the alternate tuning in `pedro/TestRobotConstants.java`. The existing `RobotConfig.java` and `pedro/Constants.java` values above remain the saved settings for `2025_LK_SpinTake` and are not overwritten.

For this test chassis, the Driver Station Robot Configuration must map the goBILDA Pinpoint as **`pinpoint` on I2C bus 1**. The test constants select the swing-arm pod, X/Y offsets (-3.75, -0.125) inches, and reversed X/Y encoder directions, along with the supplied Foresight tuning. I2C bus assignment is made in the Driver Station hardware configuration; the Java name `pinpoint` must match it. The test OpModes leave launcher and intake motors unused. They still require the Pinpoint and all four drive motors to follow the field route.
