# BIOBUZZ Pedro route previews

Open the official [Pedro Pathing Visualizer](https://visualizer.pedropathing.com/) on the Mac, choose **File → Import**, and select either `.pp` file here. The files use the Visualizer's built-in BIOBUZZ field map and show an 18-inch robot with heading arrows and path traces.

- `BioBuzz_Red_Auto.pp`: red wall start → red flower pickup approach → red audience-cell aiming standoff.
- `BioBuzz_Blue_Auto.pp`: blue wall start → blue flower pickup approach → blue rear-cell aiming standoff.

The first path includes a 1 second wait at the pickup pose, matching the autonomous intake dwell. Intake is off during both driving legs. The robot stops at the HIVE aiming standoff; no launcher is implemented.

The Pedro web visualizer previews path geometry and estimated motion. Its animation is not a physics-certified prediction of the robot's actual route. It also cannot guarantee clearance against the real robot, HIVE position, or field tolerances. Check the route on the field at low speed before competition use.
