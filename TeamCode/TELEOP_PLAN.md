# BioBuzz TeleOp controls

`BioBuzz: Drive Practice` uses gamepad 1 for driving and mechanisms. Mechanism controls work while the driver is moving.

| Gamepad 1 input | Action |
| --- | --- |
| Left stick Y / X | Forward/backward / strafe |
| Right stick X | Rotate; HIVE tag aim assist turns the chassis when the stick is centered |
| Hold left bumper | Precision drive at 35% |
| Left trigger | Intake; variable power from trigger position |
| Right trigger | Shoot: run launcher, then feed after the one second spin-up |
| Hold left + right triggers | Keep collecting during spin-up, then shoot/feed while still driving |
| Tap Y | Toggle launcher pre-spin; it does not feed until right trigger is held |
| Hold right bumper | Reverse intake to clear a jam (ignored while shooting) |
| Hold B | Reverse launcher at 1500 RPM for a short check |
| D-pad up/down/left/right | Pedro path 12 in forward/back/left/right from current pose |
| A | Run a 12 in square and return to starting pose |
| X | Cancel the current path |

For positive intake, the code commands `motor2B` (`INTAKE_MOTOR_1`) negative and `motor3B` (`INTAKE_MOTOR_2`) positive, matching Intake Pair Test. `AuxiliaryMotors.setMechanism()` applies those signs for both TeleOp and autonomous while commanding the launcher in RPM.

To reverse the launcher pair direction, change `RobotConfig.LAUNCHER_DIRECTION_SIGN` from `1.0` to `-1.0`. Keep it at `1.0` for the current direction. `B` provides a temporary reverse command at 1500 RPM. Adjust the distance-based launcher RPM curve in `RobotConfig.java` after measuring shot performance.

Shot RPM is estimated from Limelight tag distance when a fresh HIVE tag is visible; otherwise it uses the robot's distance from field center. The current near/far RPM curve and maximum are in `RobotConfig`. Validate motor direction and shot speed with the robot secured before running on the floor; software cannot confirm which way a motor physically turns or whether the shot curve is tuned for the game piece.
