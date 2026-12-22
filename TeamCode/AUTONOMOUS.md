# BioBuzz autonomous: quick map

For a drive-only route tour, select **BioBuzz Full Route: Red/Blue (Drive Only)**. It follows every
route leg and keeps the route's wait points, including the three shot stops, but does not initialize
or command launcher/intake motors. It runs without the competition time guard, drives to the park
point after the route, and uses only the four drive motors and Pinpoint. Its forward velocity cap is
the supplied 59.03 in/s maximum; strafe remains capped by the supplied 47.32 in/s achievable value.
The Garden sweep is set to y=20 inches to provide more wall clearance; update the route preview if
you change that point.

You only need to edit two files for normal tuning:

1. `RobotConfig.java` — robot settings such as speeds, time limits, launcher RPM, and intake power.
2. `opmodes/auto/route/BioBuzzRoute.java` — where the robot drives, what each step does, and how
   long it waits.

The other files run the route and show status. Leave them alone when you are just changing paths or
testing settings.

One route, written once in red coordinates; blue is the same route rotated 180 degrees about the
field center. Path geometry is unchanged from `paths/BioBuzz_Red_Auto.pp`.

## Where things are

| File (`src/main/java/org/firstinspires/ftc/teamcode/...`) | Job |
|---|---|
| `opmodes/auto/route/BioBuzzRoute.java` | **Edit the route here:** drive points, step order, mechanism actions, and waits. |
| `RobotConfig.java` | **Edit settings here:** speeds, time limits, hardware names, launcher and intake values. |
| `opmodes/auto/route/RouteModel.java` | Shared route pieces: legs, steps, blocks, and Red/Blue conversion. Usually leave this alone. |
| `opmodes/auto/route/RoutePlanning.java` | Park choice and time estimates. Usually leave this alone. |
| `opmodes/auto/BioBuzzAutoBase, Red, Blue` | FTC entry points. Red and Blue use the same route. |
| `opmodes/auto/run/AutoController.java` | Runs the auto. Its clearly marked sections handle driving, route steps, launcher/intake, Pinpoint checks, and status display. |

`BioBuzzRoute.java` is short and has one named method for each route block. Open a block method to
see and edit its drive steps. Route data is kept in `RouteModel.java`; park and timing rules are in
`RoutePlanning.java`. You normally do not need to edit those two files.

## What changed from the old auto, and why

* **Slower auto speed caps** (`RobotConfig.AUTO_MAX_VELOCITY/ACCELERATION/DECELERATION` = 45/30/35).
  The tuned strafe top speed is 61.8 in/s but the cap was 60, so sideways legs left the controllers
  no spare power and the robot jittered. TeleOp keeps 60/35/45. The time guard picks the same blocks at
  either speed (the whole route does not fit in 30 s), so this costs no scoring.
* **Lean loop.** Telemetry and Panels were rebuilt and pushed every pass (the route was redrawn each
  time), hub writes were repeated every pass, and the Pinpoint was polled during the run. Now telemetry
  goes out about 5 times a second, unchanged motor commands are skipped, and the Pinpoint is only
  checked in init and at START.
* **Pinpoint only.** This route uses the Pinpoint localizer. If the device is missing, unreadable, or
  not READY, the auto stays still and displays the fault. There is no drive-encoder fallback.
* **Sturdier end-of-step detection** (path done, Pedro "at end", or settled near the end).
* **A stuck or slow drive parks instead of freezing** the robot mid-field.

## Pinpoint dead?

Normal use needs a healthy Pinpoint; if it is not READY at START the auto stays still and shows why.
If the Pinpoint is physically dead or unplugged, repair it before running this route. Autonomous
does not switch to drive-wheel encoders, which drift badly on the strafing legs in this route.

## Shots

Feeding waits until both launcher motors reach `AUTO_LAUNCHER_READY_FRACTION` (90%) of the target
RPM, or `AUTO_FEED_MAX_WAIT_SECONDS` (2 s), whichever comes first. The `Feed` telemetry line says which.

## Tuning knobs (all in `RobotConfig.java` unless noted)

* Jitter or weird motion: lower `AUTO_MAX_VELOCITY` / `AUTO_MAX_ACCELERATION`.
* Blocks skipped that you want: raise speed in 5 in/s steps, or trim waits at the top of `BioBuzzRoute`.
* Shot timing: `AUTO_SHOOTER_SPINUP_SECONDS`, `AUTO_FEED_POWER`.

## Reading the Driver Station

* `BUILD` confirms the robot has this code.
* `Loop time` should be roughly 5 to 20 ms. If it says `SLOW`, something is hogging the loop.
* `Plan` is the predicted run/skip list; `Skipped` shows what actually got cut and why.
* `Pinpoint` must say READY before you press START.

## Not verified on hardware

The code has not been verified on a robot. Check the build in Android Studio before deploying, then
first run with the wheels raised and at low speed.
