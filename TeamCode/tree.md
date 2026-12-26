# BioBuzz 27050: where everything is

All robot code: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` (written `teamcode/` below).
Simple rule: **numbers you change live in `config/`**, **one file per robot part in `subsystems/`**, **`robot/Robot.java` puts the parts together**, and the **auto** and **TeleOp** only talk to `Robot`.

## The files
```
teamcode/
├── config/                       ONLY the numbers you edit
│   ├── RobotConfig.java            hardware names, motor directions, encoder ticks per rev
│   ├── FieldConfig.java            field size, HIVE, FLOWERS, GARDEN, LOADING ZONE, and every robot position (start, shooting spots, park)
│   ├── ShotConfig.java             THE shot table (distance in -> flywheel RPM), launcher PIDF, "at speed" rule, feeder RPM
│   ├── GateConfig.java             the two gate servos: names, open/closed positions, how long they take to open
│   ├── TurretConfig.java           turret servo names, direction, centre, degrees of travel, +/-90 limit, trim
│   ├── VisionConfig.java           Limelight name, AprilTag pipeline slot, tag ids, how much the camera may correct the aim
│   └── AutoConfig.java             auto speeds, feed time, pickup times, time limits, switches for extras
│
├── subsystems/                   one file per part of the robot
│   ├── Intake.java                 intake/feeder motors: collect with power, feed at a steady RPM
│   ├── Gate.java                   the two gate servos: closed by default, open only while shooting
│   ├── Launcher.java               the two flywheels: set RPM, read RPM, "at speed"
│   ├── ShotTable.java              distance -> RPM (linear interpolation of ShotConfig.POINTS), distance to a HIVE cell
│   ├── Turret.java                 the servo turret: set an angle, soft limits, "has it arrived", trim
│   ├── PinpointCheck.java          checks the Pinpoint is READY before the match (the auto will not start if not)
│   └── vision/
│       ├── HiveCamera.java         the Limelight: our-alliance tags only, aim correction, "which cell is up"
│       └── AimCorrector.java       the camera's small correction of the odometry aim, with camera-delay compensation (pure maths)
│
├── robot/
│   ├── Robot.java                  ONE object used by auto and TeleOp: drive, intake, launcher, turret, camera, Pinpoint check.
│   │                               Answers "what RPM?", "at speed?", "aimed?", "ready to feed?". Call update() once per loop.
│   ├── Faults.java                 plain-English problems for the Driver Station (shows NOTHING when all is well)
│   └── MatchState.java             the position the auto leaves for TeleOp
│
├── auto/match/                   the match autonomous
│   ├── AutoRed.java                the "AUTO Red" OpMode (a few lines)
│   ├── AutoBlue.java               the "AUTO Blue" OpMode (a few lines)
│   ├── MatchAuto.java              plays the route: drives, picks up, shoots only when ready, parks in time
│   ├── MatchRoute.java             THE ROUTE as plain data, one line per move / step (red side; blue is the same rotated 180 degrees)
│   └── MovePaths.java              turns a Move into a Pedro path
│
├── teleop/
│   ├── MatchTeleOp.java            the "TELEOP" OpMode (Forza driving, shoot, go-to-shooting-spot, park)
│   └── Controls.java               THE BUTTON MAP: one line per button
│
├── tests/
│   └── TestSuite.java              ONE test OpMode with a menu: wheels, intake, launcher, turret, camera, shot table, odometry
│
├── opmodes/teleop/
│   └── TwoBallSpinTest.java        your original "Two Ball Spin" test OpMode, exactly as it was (untouched)
│
├── (TeamCode/paths/)             BioBuzz_Red_Auto.pp and BioBuzz_Blue_Auto.pp: the auto route for the Pedro Pathing visualizer
│                                 (open it at visualizer.pedropathing.com to see or edit the path). Blue is red rotated 180 degrees.
│                                 Editing a .pp does NOT change the robot: copy new numbers into auto/match/MatchRoute.java
│                                 and config/FieldConfig.java.
│
├── ZZ/                           the original ZZ helper classes (servo, motors, camera stream...). TwoBallSpinTest uses
│                                 ZZ_ServoSSR and ZZ_CameraStream. Original files, untouched. The match code does not use them.
│
└── pedro/                        PedroPathing setup (from the template)
    ├── Constants.java              drivetrain motor directions, Pinpoint pod offsets/directions, follower speeds
    ├── Tuning.java                 registers Pedro's AutoTune
    ├── PanelsRobotView.java        draws the robot and both HIVE cells on the Panels field page
    └── procedures/                 Pedro's tuners. Not ours; leave them alone
```

## The hardware the code uses
Driver Station Robot Configuration: **`2025_LK_SpinTake`**. A name here must match the Driver Station configuration exactly, or INIT stops and names the missing device.

| Part | Config name | Defined in |
| --- | --- | --- |
| Drive, front-left / front-right / back-left / back-right | `motor0` / `motor1` / `motor2` / `motor3` | `config/RobotConfig.java` (directions in `pedro/Constants.java`) |
| Launcher flywheels (a pair) | `motor0B`, `motor1B` | `config/RobotConfig.java` (28 ticks/rev, both FORWARD) |
| Intake / feeder rollers (a pair) | `motor2B` (reversed), `motor3B` | `config/RobotConfig.java` (145.1 ticks/rev) |
| goBILDA Pinpoint odometry | `odo` | `config/RobotConfig.java`; pod offsets and directions in `pedro/Constants.java` |
| Gate servos (keep balls from flying out): right / left | `servo2` / `servo3` | `config/GateConfig.java` (positions copied from the Two Ball Spin test) |
| Turret servos (positional, front 180 degrees only) | `servo0` (and `servo1`, off until verified) | `config/TurretConfig.java` |
| Limelight 3A (rides on the turret) | `limelight` | `config/VisionConfig.java` (AprilTag pipeline slot there too) |

No colour sorter, no floor camera. The old `color` sensor in the saved configuration is not used.
The drivetrain code assumes port 0 is front-left, 1 front-right, 2 back-left, 3 back-right: confirm with Pedro's Mecanum tuner.

## "I want to change ..." (where to go)
| I want to ... | Go to |
| --- | --- |
| rename a motor/sensor, flip a motor direction | `config/RobotConfig.java` (drive directions: `pedro/Constants.java`) |
| use a different flywheel / intake motor (ticks per rev) | `config/RobotConfig.java` `*_TICKS_PER_REV` |
| change shot RPM at a distance, or add a measured point | `config/ShotConfig.java` `POINTS`: one line `{distance in, RPM}` |
| tune flywheel speed holding | `config/ShotConfig.java` `LAUNCHER_P / F`, `READY_FRACTION` |
| centre the turret, flip its direction, set its travel | `config/TurretConfig.java` |
| fix a gate that opens the wrong way, or its open/closed positions | `config/GateConfig.java` (test with `TEST SUITE` > Gates) |
| let balls in only when the gates are open | `config/GateConfig.java` `OPEN_WHILE_INTAKING = true` |
| turn on the second turret servo | `config/TurretConfig.java` `USE_SERVO1` (after centring, direction and travel are right) |
| change the Limelight name or pipeline | `config/VisionConfig.java` |
| make the camera correct the aim more / less | `config/VisionConfig.java` `VISION_GAIN`, `MAX_VISION_CORRECTION_DEGREES` |
| change a button | `teleop/Controls.java` (one line per button) |
| change how long the shoot burst lasts | `config/ShotConfig.java` `BURST_SECONDS` (and `BURST_READY_TIMEOUT_SECONDS`) |
| move a start / shooting / park position | `config/FieldConfig.java` |
| change what the auto does, or its order | `auto/match/MatchRoute.java` |
| change auto speeds, feed time, pickup times, time limits | `config/AutoConfig.java` |
| change drivetrain / Pinpoint pod offsets / follower tuning | `pedro/Constants.java` |
| use a different drivetrain or odometry | `pedro/Constants.java` + the names in `config/RobotConfig.java` |
| check each part on the robot | run `TEST SUITE` on the Driver Station |

## The driver controls (one controller)
```
        LEFT TRIGGER (not used)                          RIGHT TRIGGER = SHOOT (tap once = a burst, tap again = cancel)
        LEFT BUMPER  = hold the gates open by hand       RIGHT BUMPER  = intake (hold)

        LEFT STICK  = drive (up/down forward/back,       Y = other HIVE cell is up     
                      left/right slide sideways)         X = reverse the intake
        D-PAD up    = flywheel pre-spin on/off           A = drive to the shooting spot
        D-PAD down  = park                               B = (not used)
        D-PAD left / right = turret trim                 RIGHT STICK X = turn
        (in INIT: left = RED, right = BLUE)              BACK = reset position to the corner
```
A burst: tap RIGHT TRIGGER, the flywheels spin up and the turret aims, then the gates open and the intake feeds for `BURST_SECONDS` (4.5 s). Moving a stick cancels an automatic drive. Nothing depends on how hard you press (the trigger counts as pressed past halfway).

## Driver Station problems
When something is wrong the Driver Station shows a line starting with `!!` that says what and which part (for example which flywheel is not turning, or that the Limelight sends no data). When all is well there are no such lines: copy the line as it is and it points at the fix.

## How a shot works
1. `Robot.update()` aims the turret from odometry at the chosen HIVE cell (the camera only nudges it).
2. `ShotTable` turns the distance to that cell into an RPM and `Launcher` spins to it.
3. Feeding starts only when `Robot.readyToFeed()` is true: flywheels at speed, turret aimed, and the gates open (they are closed the rest of the time).

## Bring-up order (robot RAISED, wheels off the ground)
Run `TEST SUITE` and go through it in order: drive wheels, intake and feeder, gates, launcher, turret (centre, then by angle), Limelight, odometry (push 24 in and compare with a tape measure), shot table. Then run `AUTO Red` / `AUTO Blue` slowly with no balls, then with balls.

## Not part of the code
`libs/` and `TeamCode/lib/` are from the FTC template (signing key and the annotation processor the build needs). Do not delete.
