# BioBuzz autonomous: quick map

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
| `opmodes/auto/BioBuzzAutoBase, Red, Blue` | FTC entry points. Red and Blue use the same route. |
| `opmodes/auto/route/Leg, Step, Block, Route` | Route building pieces. A leg is one drive, steps group into blocks. |
| `opmodes/auto/route/Alliance.java` | Rotates the red route for blue. |
| `opmodes/auto/route/ParkPlanner.java` | Chooses how to drive to the park spot. |
| `opmodes/auto/route/TimeGuard.java`, `RouteTiming.java` | Estimates whether another block fits in the 30 s auto. |
| `opmodes/auto/run/AutoController.java` | Starts and updates the autonomous program. |
| `opmodes/auto/run/RouteRunner.java` | Moves through route steps and handles parking. |
| `opmodes/auto/run/PathBuilder.java` | Turns the route's points into Pedro drive paths. |
| `opmodes/auto/run/AutoMechanisms.java` | Runs the launcher and intake for each step. |
| `opmodes/auto/run/AutoDashboard.java` | Shows pose, step, faults, and timing on Driver Station and Panels. |
| `opmodes/auto/run/PinpointHealth.java` | Checks the Pinpoint before the robot moves. |

The auto folder has three parts: selectable FTC modes at the top, the route in `route/`, and
supporting code in `run/`.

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
