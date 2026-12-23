# BioBuzz TeleOp controls

`BioBuzz: Drive Practice` uses gamepad 1 for driving and mechanisms. Mechanism controls work while the driver is moving.

| Gamepad 1 input | Action |
| --- | --- |
| Left stick Y / X | Forward/backward / strafe |
| Right stick X | Rotate; HIVE tag aim assist turns the chassis when the stick is centered |
| Hold left bumper | Precision drive at 35% |
| Left trigger | Intake; variable power from trigger position |
| Right trigger | Shoot: run launcher, then transfer at 1000 RPM after spin-up |
| Hold left + right triggers | Collect during spin-up; transfer takes over at 1000 RPM when shooting starts |
| Tap Y | Toggle launcher pre-spin; it does not feed until right trigger is held |
| Hold right bumper | Reverse intake to clear a jam (ignored while shooting) |
| Hold B | Reverse launcher at 1500 RPM for a short check |
| D-pad up/down/left/right | Pedro path 12 in forward/back/left/right from current pose |
| A | Run a 12 in square and return to starting pose |
| X | Cancel the current path |

For positive intake, the code commands `motor2B` (`INTAKE_MOTOR_1`) negative and `motor3B` (`INTAKE_MOTOR_2`) positive, matching Intake Pair Test. Collection uses power control; shooting uses encoder velocity at 1000 RPM for the feeder pair. `AuxiliaryMotors.setMechanism()` applies the motor signs in both TeleOp and autonomous.

To reverse the launcher pair direction, change `RobotConfig.LAUNCHER_DIRECTION_SIGN` from `1.0` to `-1.0`. Keep it at `1.0` for the current direction. `B` provides a temporary reverse command at 1500 RPM. Adjust the distance-based launcher RPM curve in `RobotConfig.java` after measuring shot performance.

Shot RPM uses fresh Limelight HIVE-tag distance when available and falls back to robot pose distance otherwise. It targets 1650 RPM nearby and 1750 RPM from the far corner. Validate motor direction and shot speed on the robot; software cannot confirm the physical direction or calibrate the curve for the game piece.
