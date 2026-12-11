# BIOBUZZ Pedro route previews

New to the field layout? Open [the Blue start picture](Blue_Auto_Visual_Guide.svg) first. It shows exactly which end faces inward and the two auto stops. For the MacBook dashboard and button-by-button connection steps, see [MAC_PANELS_GUIDE.md](MAC_PANELS_GUIDE.md).

For the exact coordinates and headings for all Blue and Red waypoints, see [BIOBUZZ_AUTO_ROUTE_COORDINATES.md](BIOBUZZ_AUTO_ROUTE_COORDINATES.md).

Open the official [Pedro Pathing Visualizer](https://visualizer.pedropathing.com/) on the Mac, choose **File → Import**, and select either `.pp` file here. The files use the Visualizer's built-in BIOBUZZ field map and show an 18-inch robot with heading arrows and path traces.

## Start placement

Use the start pose shown in autonomous telemetry. The current base starts red at `(59.25, 14, 90°)` and blue at `(84.75, 130, 270°)`; these are on the Hive side of the field, not the old wall start. Confirm field axes and robot orientation before running. See [the route coordinate sheet](BIOBUZZ_AUTO_ROUTE_COORDINATES.md).

- `BioBuzz_Red_Auto.pp`: nominal red route geometry from `auto/route/BioBuzzRoute`, including garden, both flower routes, both Hive visits, and park.
- `BioBuzz_Blue_Auto.pp`: the same route rotated 180° for blue.

The Java autonomous handles mechanisms and timed waits. The previews show nominal geometry only; early park routing is chosen dynamically from the robot's current pose, and the previews do not simulate the shooter, feeder, or placement mechanism.

The Pedro web visualizer previews path geometry and estimated motion. Its animation is not a physics-certified prediction of the robot's actual route. It also cannot guarantee clearance against the real robot, HIVE position, or field tolerances. Check the route on the field at low speed before competition use.
