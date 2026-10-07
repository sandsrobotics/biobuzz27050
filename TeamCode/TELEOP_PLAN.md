# TeleOp design and bring-up

## Current driver-practice controls

Use `BioBuzz: Drive Practice` for drivetrain practice and initial manual control of the four auxiliary motors.

| Controller | Input | Action |
| --- | --- | --- |
| Gamepad 1 | Left stick Y | Forward/backward |
| Gamepad 1 | Left stick X | Strafe |
| Gamepad 1 | Right stick X | Rotate |
| Gamepad 1 | Hold left bumper | Precision drive at 35% |
| Gamepad 2 | A / X | `motor0B` forward / reverse |
| Gamepad 2 | B / Y | `motor1B` forward / reverse |
| Gamepad 2 | D-pad up / down | `motor2B` forward / reverse |
| Gamepad 2 | D-pad left / right | `motor3B` forward / reverse |
| Gamepad 1 | D-pad up/down/left/right | Pedro path 12 in forward/back/left/right from current pose |
| Gamepad 1 | A | Run a 12 in square and return to starting pose |
| Gamepad 1 | X | Cancel the current path |

Auxiliary motor buttons are hold-to-run; releasing both buttons for a motor stops it. They use the full `[-1, 1]` motor power range. This is robot-centric drive: forward is relative to the robot's current facing. Pedro macros start from the measured Pinpoint pose and preserve the current heading. Manual stick input interrupts a running path. Check motor mapping and direction with the robot safely raised before driving on the floor. Use the Pinpoint pose telemetry to verify that forward/left movement and heading agree with the field.

## Full TeleOp structure

Keep one competition TeleOp and split the code by responsibility:

- Drive subsystem: own the Pedro follower and drive speed modes.
- Each mechanism subsystem: own its motors/servos and expose actions such as `intakeIn()`, `stop()`, or `setTarget()`.
- TeleOp OpMode: read controls, call subsystem actions, and report concise driver status.

Suggested controller split: gamepad 1 drives; gamepad 2 operates mechanisms. Keep a held-button action for continuous motion, use press-edge detection for one-shot toggles, and make neutral input stop motors. The `motor0B`–`motor3B` devices are individually controllable; their mechanism purpose and safe direction still need to be recorded before assigning presets or mechanism automation.

## Next implementation steps

1. Secure the robot and verify each auxiliary motor's identity and direction before using full-power operation on the floor. Confirm the gamepad mapping matches the mechanisms.
2. Verify drive directions and Pinpoint heading, then try each 12 in single-leg macro in a clear area. Compare travel with a tape measure; tune the Pedro configuration if needed.
3. Run the 12 in square only after single-leg moves start and stop reliably. Compare the ending pose with the start and tune the distance or localization/follower settings based on measured error.
4. Confirm the mechanism inventory from Driver Station configuration and on-robot wiring: device name, type, physical mechanism, and safe movement direction. Add mechanism-specific presets only after confirming sensors and travel limits.
5. Decide whether drivers want field-centric drive after robot-centric control is predictable. If added, provide an explicit heading-zero action and a robot-centric fallback.
6. Practice complete driver sequences and tune speed scaling and button placement from driver feedback before adding further automation.

## Information needed to finish the mechanism map

The repo does not contain BioBuzz's physical chassis dimensions or CAD, so 12 in is a short software test distance, not a claimed robot dimension or field strategy. Measure the built chassis before planning clearance or game routes. For each actuator, record its exact Robot Configuration name and type, where it is plugged in, what it moves, and which direction is safe. Also note whether it has an encoder, limit switch, or other sensor. This prevents assigning mechanism presets or travel limits by guesswork.
