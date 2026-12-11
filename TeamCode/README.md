# BioBuzz TeamCode

Robot code lives under `src/main/java/org/firstinspires/ftc/teamcode` and is grouped by job:

- `pedro/` holds the single source of truth for the drive, Pinpoint, and Pedro follower configuration.
- `RobotConfig.java` holds hardware-map device names, matching the DECODE repo's `Configuration.java` pattern.
- `auto/` holds the autonomous (route data, runner, telemetry); `opmodes/auto/` holds the thin OpModes. See [AUTONOMOUS.md](AUTONOMOUS.md).
- `subsystems/` is where mechanism code belongs as hardware becomes final. Each subsystem should own its devices and expose small actions such as `intake()`, `stop()`, or `setTarget()`.
- `opmodes/teleop/` holds the driver controls. `BioBuzzDriveTeleOp` is a robot-centric mecanum drive bring-up OpMode with a slow mode and pose telemetry. Keep gamepad mapping here; do not duplicate motor setup across OpModes.

## What is configured now

`pedro/Constants.java` creates a PedroPathing 3.x follower from the intern repo's mecanum motor names, goBILDA Pinpoint setup, and Foresight values. `pedro/Tuning.java` registers the Mecanum, Pinpoint, Tests, and Foresight procedures on Pedro AutoTune. `opmodes/auto/PedroStraightLineTest.java` is a disabled 12-inch Ivy path test. `opmodes/auto/BioBuzzFieldLoopAuto.java` is a disabled, mechanism-free 8-inch square practice route for learning Pedro's local X/Y movement and checking whether the robot returns near its start pose.

The current Driver Station configuration is `2025_LK_SpinTake`. Its reported device names are `motor0` through `motor3`, color sensor `color`, and Pinpoint `odo`. The reported I2C wiring is bus 0 for the built-in IMU, bus 1 port 0 for the color sensor, and bus 2 port 0 for the Pinpoint. Pedro uses the Pinpoint for localization; the color sensor is recorded for later mechanism/vision work and is not part of Pedro setup.

These values are starting assumptions, not hardware sign-off. Edit configured device names in `RobotConfig.java`; edit the Pinpoint pod type, offsets, and directions and Foresight measurements in `pedro/Constants.java`. The current code assumes motor0=front-left, motor1=front-right, motor2=back-left, motor3=back-right based on the intern repo; confirm the physical wheel mapping with the Mecanum Tuner. Before enabling the path test, verify all four motor names and directions, the Pinpoint device name and pod type, pod mounting offsets measured from the robot's center, encoder directions, and wheel contact/orientation. Do not run a path test while the robot is on the floor with an unverified motor mapping.

## Bring-up sequence

1. Confirm the hardware map names in the Control Hub configuration match `Constants` exactly. Lift the drivetrain so wheels are clear, then use a low-power motor direction check to confirm each wheel's direction.
2. Secure the Pinpoint in its final orientation. Confirm its Four Bar pod type and run Pedro's Pinpoint tuner to verify X/Y directions and offsets from the robot center.
3. In Pedro AutoTune, choose `Tests`, select `Localization`, then drive slowly with the gamepad. Forward should increase X, left should increase Y, and counter-clockwise rotation should increase heading.
4. Enable the 12-inch straight-line test only after those checks. Use a clear, bounded test area and be ready to stop the OpMode. Compare the reported pose with a tape measure; tune drivetrain, localization, and Foresight in that order.
5. Only after the single-line test is repeatable, enable `BioBuzzFieldLoopAuto`. Place the robot where it has at least 18 inches of clear space in the forward and left directions, with room for its full chassis; set its current center as local pose (0, 0). The route moves in an 8-inch square and ends at its starting coordinate. Compare the final pose with the start and record the error.
6. Record tuned values in `Constants.java`. Do not keep values from another chassis unless testing shows they match this robot.
7. Build teleop drive first, then add mechanism subsystems one at a time. Only after stable manual control and localization should autonomous scoring routines be added.

## Important review note

The linked intern repo's `pedro/Constants.java` has its `public class Constants` declaration commented out, so that file cannot compile as committed. The constants here restore the class and constructor and retain its robot-specific values for review. Check them against the actual BioBuzz robot before motion testing. The DECODE repo is useful as an example of organizing OpModes and subsystems, but its mechanisms and controls are season-specific and should not be copied blindly.
