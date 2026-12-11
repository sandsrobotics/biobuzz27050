# MacBook setup: see the robot and Limelight

## Before connecting

1. Build/install this updated Robot Controller app onto the Control Hub from Android Studio.
2. Power the Control Hub and wait for the Robot Controller app to finish starting.
3. On the Mac, join the robot's Control Hub Wi-Fi network. Use the network name shown in the Control Hub Wi-Fi settings/label. The Mac must be on the robot network for these local pages to load.

## Panels: main robot dashboard

Open Safari or Chrome and go to:

```text
http://192.168.43.1:8001
```

In Panels, use **OpMode Control** to select an OpMode and start/stop it. Open the **Field** widget to see the robot dot/body, front direction, route, pickup, and HIVE marker. Open **Telemetry** to read the current stage, Pinpoint pose, drive action, motor powers, and Limelight target status. The Limelight plugin provides its own camera/pipeline view when the camera is reachable and configured.

The current TeleOp starts with Blue selected. While the OpMode is still in **INIT**, press gamepad 1 **A** to select Red or **B** to select Blue. Put the robot at that alliance's wall start, point the intake/front into the field, then press START. TeleOp resets the Pinpoint pose to that selected start, so placement matters. The live field pose is an odometry estimate; the plotted route is the configured plan.

For autonomous, select **BioBuzz Auto: Blue** or **BioBuzz Auto: Red** on the Driver Station or Panels. Place it at the matching start pose shown in telemetry and listed in [the coordinate sheet](BIOBUZZ_AUTO_ROUTE_COORDINATES.md), then press START once. The current base starts red at `(59.25, 14, 90°)` and blue at `(84.75, 130, 270°)`; it runs the garden, flower, Hive, loading-zone, and park route with timed mechanism steps. The base may skip optional route blocks to preserve time for parking.

Panels can select OpModes and display the connected gamepads when its Gamepad widget is enabled. Keep the Driver Station connected as the event safety controller; use its STOP control immediately if the robot moves unexpectedly.

## Pedro AutoTune: drivetrain and localization tuning

In another browser tab, open:

```text
http://192.168.43.1:10158
```

Choose **Mecanum** to check the four drive-motor names/directions or **Pinpoint Tuner** to validate localization. Those procedures may spin or drive the robot, so raise the wheels or clear a large open area first. Do not start a motion test with the robot on a table edge or near people. AutoTune is for setup/tuning; it is separate from the match autonomous OpMode.

## If a page does not open

- Confirm the Mac is connected to the Control Hub Wi-Fi, not school Wi-Fi.
- Confirm the Robot Controller app is open and the Control Hub is awake.
- Try the address with `http://`, not `https://`.
- If your Control Hub uses a different Wi-Fi IP, read the Control Hub network settings and replace `192.168.43.1` with that IP.
- Panels is installed by the Android Studio app build. It will not appear on an older app already installed on the Control Hub.
