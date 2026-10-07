# BIOBUZZ Pedro route previews

Open the official [Pedro Pathing Visualizer](https://visualizer.pedropathing.com/) on the Mac, choose **File → Import**, and select either `.pp` file here. The files use the Visualizer's built-in BIOBUZZ field map and show an 18-inch robot with heading arrows and path traces.

## Easy start placement

No tape measure is needed. For red, press the robot against the audience-left wall. For blue, press it against the audience-right wall. In either case, center the robot on the long seam halfway up the field (the seam at Y=72 in), then point it straight into the field. The 18-inch robot centered against the wall has its center 9 inches from the wall, matching the configured start pose: red `(9, 72, 0°)`, blue `(135, 72, 180°)`. Keep clear of the loading zone and check that all four preloaded POLLEN are touching the robot.

- `BioBuzz_Red_Auto.pp`: easy red wall start → nearest red Flower pollen pickup → red audience-cell aiming standoff.
- `BioBuzz_Blue_Auto.pp`: easy blue wall start → nearest blue Flower pollen pickup → blue rear-cell aiming standoff.

The first path includes a 1 second wait at the pickup pose, matching the autonomous intake dwell. Intake is off during both driving legs. The robot stops at the HIVE aiming standoff; no launcher is implemented.

The Pedro web visualizer previews path geometry and estimated motion. Its animation is not a physics-certified prediction of the robot's actual route. It also cannot guarantee clearance against the real robot, HIVE position, or field tolerances. Check the route on the field at low speed before competition use.
