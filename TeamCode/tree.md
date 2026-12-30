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
│   ├── PollenSensorConfig.java      ball sensor distances, how fast the intake stops when full, RGB light colors
│   ├── TurretConfig.java           turret servos, limits and aiming
│   ├── ColorSorterConfig.java       color thresholds and servo positions from TwoBallSpinTest
│   ├── FlowerArmConfig.java         paired flower pickup servo names and up/down positions
│   ├── VisionConfig.java           turret webcam settings, tag ids (and the Limelight, only for TEST SUITE)
│   └── AutoConfig.java             auto speeds, feed time, longest wait before a shot, pickup times, wait for the partner's tip
│
├── subsystems/                   one file per part of the robot
│   ├── Intake.java                 intake/feeder motors: collect with power, feed at a steady RPM
│   ├── Gate.java                   the two gate servos: closed by default, open only while shooting
│   ├── ColorSorter.java             color1/color2 sensors control the servo0 color diverter
│   ├── BallSensors.java            FULL = 4 balls: stops the intake in the TeleOps, and the two RGB lights
│   ├── FlowerArm.java              paired flower pickup servos, stowed UP by default
│   ├── Launcher.java               the two flywheels: set RPM, read RPM, "at speed"
│   ├── CellTurret.java             turret aiming, the same for the auto and both TeleOps
│   ├── ShotTable.java              distance -> RPM (linear interpolation of ShotConfig.POINTS), distance to a HIVE cell
│   ├── PinpointCheck.java          checks the Pinpoint is READY before the match (the auto will not start if not)
│   └── vision/
│       ├── HiveCamera.java         body-mounted Limelight: only used by TEST SUITE
│       ├── HiveWebcam.java         turret webcam: finds our cells' tags, their height and distance; works out its own tilt in INIT
│       └── HiveState.java          WHICH CELL IS UP: webcam, ball count and the driver's Y in one answer
│
├── robot/
│   ├── Robot.java                  ONE object used by auto and TeleOp: drive, intake, launcher, gates, color sorter, flower arm, camera, Pinpoint.
│   │                               Answers "what RPM?", "at speed?", "too close?", "full?". Call update() once per loop.
│   ├── Faults.java                 plain-English problems for the Driver Station (shows NOTHING when all is well)
│   ├── Tasks.java                  EVERYTHING THE ROBOT CAN DO, one method per task (Ivy commands): shoot, drive, collect, flower, park... Auto and TeleOps
│   └── MatchState.java             the position the auto leaves for TeleOp
│
├── opmodes/
│   ├── auto/                       all match auto code in one place
│   │   ├── AutoRedAud.java         red, back to the AUDIENCE wall: shoots at once
│   │   ├── AutoRedFar.java         red, back to the far wall: waits for the partner's tip
│   │   ├── AutoBlueAud.java        blue, back to the AUDIENCE wall: same route as AutoRedFar
│   │   ├── AutoBlueFar.java        blue, back to the far wall: same route as AutoRedAud
│   │   ├── MatchAuto.java          THE AUTO PLANS: nearStart() and farStart(), lists of tasks
│   │   ├── MatchRoute.java         the paths (red side; blue is rotated 180 degrees)
│   │   ├── PathDrive.java          drives a list of Moves with Pedro, holds the end spot, gives up if blocked
│   │   └── MovePaths.java          turns a Move into a Pedro path
│   └── teleop/                     all driver-controlled modes in one place
│       ├── MatchTeleOp.java        the "TELEOP" OpMode: which button starts which task
│       ├── VKTelOp.java            "VKTelOp": TELEOP plus a few buttons
│       ├── Controls.java           THE match button map
│       ├── CameraAimTeleOp.java    drive + turret camera aiming only, for tuning
│       └── TwoBallSpinTest.java    mechanism and color-sorter bench test
│
├── tests/
│   ├── FlywheelPIDFTuner.java      tunes the flywheel speed control
│   └── TestSuite.java              ONE test OpMode with a menu: wheels, intake, color sorter, gates, launcher, flower arm, camera, shot table, odometry
│
├── (TeamCode/paths/)             BioBuzz_Red_Auto.pp and BioBuzz_Blue_Auto.pp: the auto route for the Pedro Pathing visualizer
│                                 (open it at visualizer.pedropathing.com to see or edit the path). Blue is red rotated 180 degrees.
│                                 Editing a .pp does NOT change the robot: copy new numbers into opmodes/auto/MatchRoute.java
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
Driver Station Robot Configuration: the **2026 BioBuzz** configuration. The Pinpoint must be named `odo` and mapped to Control Hub I2C port 2. Device names in code must match the Driver Station configuration.

| Part | Config name | Defined in |
| --- | --- | --- |
| Drive, front-left / front-right / back-left / back-right | `motor0` / `motor1` / `motor2` / `motor3` | `config/RobotConfig.java` (directions in `pedro/Constants.java`) |
| Launcher flywheels (a pair) | `motor0B`, `motor1B` | `config/RobotConfig.java` (28 ticks/rev, both FORWARD) |
| Intake roller / transfer roller | `motor3B` (MOTOR_IN, forward) / `motor2B` (MOTOR_TRANS, reversed) | `config/RobotConfig.java` (145.1 ticks/rev) |
| goBILDA Pinpoint odometry | `odo` | `config/RobotConfig.java`; pod offsets and directions in `pedro/Constants.java` |
| Gate servos (keep balls from flying out): right / left | `servo3` / `servo2` | `config/GateConfig.java` (names and positions copied from TwoBallSpinTest) |
| Color sensors (top / bottom) and color diverter | `color1` / `color2` / `servo0` | `config/RobotConfig.java` and `config/ColorSorterConfig.java` |
| Flower pickup arm servos (both forward) | `servo3B` / `servo5B` | `config/FlowerArmConfig.java` (UP: 0.817 / 0.179; DOWN: 0.313 / 0.683) |
| Limelight 3A (fixed to the robot body) | `limelight` | `config/VisionConfig.java` (AprilTag pipeline slot there too) |
| Webcam (streamed by Two Ball Spin test) | `Webcam 1` | `config/RobotConfig.java` |

The Two Ball Spin test and match code share the configured motor, gate, color sensor, and servo names. The match auto and both TeleOps aim with the turret (odometry, plus the webcam once it sees the tags); the chassis only aims if the turret servos are missing. No Limelight is required.
The drivetrain code assumes port 0 is front-left, 1 front-right, 2 back-left, 3 back-right: confirm with Pedro's Mecanum tuner.

## "I want to change ..." (where to go)
| I want to ... | Go to |
| --- | --- |
| rename a motor/sensor, flip a motor direction | `config/RobotConfig.java` (drive directions: `pedro/Constants.java`) |
| use a different flywheel / intake motor (ticks per rev) | `config/RobotConfig.java` `*_TICKS_PER_REV` |
| change shot RPM at a distance, or add a measured point | `config/ShotConfig.java` `POINTS`: one line `{distance in, RPM}` |
| tune flywheel speed holding | `config/ShotConfig.java` `LAUNCHER_P / F`, `READY_FRACTION` |
| set the flower arm's up/down servo positions | `config/FlowerArmConfig.java` |
| fix a gate that opens the wrong way, or its open/closed positions | `config/GateConfig.java` (test with `TEST SUITE` > Gates) |
| let balls in only when the gates are open | `config/GateConfig.java` `OPEN_WHILE_INTAKING = true` |
| change the Limelight name or pipeline | `config/VisionConfig.java` |
| change optional camera checks | `config/VisionConfig.java` |
| change a button | `opmodes/teleop/Controls.java` (one line per button) |
| change how long a shot feeds, or how long it waits to be ready | `config/ShotConfig.java` `FEED_SECONDS`, `SHOT_WAIT_SECONDS` |
| move a start / shooting / park position | `config/FieldConfig.java` (`START` = by our GARDEN, `START_FAR` = the opposite wall) |
| change what the auto does, or its order | `opmodes/auto/MatchAuto.java`: `nearStart()`, `farStart()` |
| add something new the robot can do | a new method in `robot/Tasks.java`, then use it in an auto plan or on a button |
| change a path the auto drives | `opmodes/auto/MatchRoute.java` |
| change auto speeds, feed time, pickup times, time limits | `config/AutoConfig.java` |
| change drivetrain / Pinpoint pod offsets / follower tuning | `pedro/Constants.java` |
| use a different drivetrain or odometry | `pedro/Constants.java` + the names in `config/RobotConfig.java` |
| check each part on the robot | run `TEST SUITE` on the Driver Station |

## The driver controls (one controller)
```
        LEFT TRIGGER = HOLD: park                        RIGHT TRIGGER = SHOOT (tap once = a burst, tap again = cancel)
        LEFT BUMPER  = HOLD: front of the up hive        RIGHT BUMPER  = intake ON / OFF (tap)

        LEFT STICK  = drive (up/down forward/back,       Y = other HIVE cell is up
                      left/right slide sideways)         X = HOLD: gates open by hand
        D-PAD down/up = start side in INIT               A = not used
        D-PAD left/right = alliance in INIT              B = flower arm UP / DOWN toggle
        (in INIT: left = RED, right = BLUE)              RIGHT STICK X = turn
                                                         BACK = hold 1 s: reset pose to START
```
That is TELEOP (`MatchTeleOp`). `VKTelOp` has the same hold-to-drive buttons plus HOLD A = beside the up hive; what differs is listed at the top of `Controls.java`.

A shot (`shoot()` in `robot/Tasks.java`): tap RIGHT TRIGGER, the gates open, and as soon as the flywheels are at speed and the turret is on the cell (1.5 s at most) intake and transfer feed for `FEED_SECONDS` (2 s). Right bumper toggles both intake rollers on/off. B toggles the flower arm; it starts UP and returns UP when a match ends. Let go of a hold-to-drive button to stop; the sticks do nothing while you hold it.

## Driver Station problems
When something is wrong the Driver Station shows a line starting with `!!` that says what and which part (for example which flywheel is not turning). When all is well there are no such lines: copy the line as it is and it points at the fix.

## How a shot works
1. The turret points at the chosen HIVE cell (place the robot with the turret STRAIGHT AHEAD). No turret in the configuration: the whole robot turns to face it.
2. `ShotTable` turns the distance to that cell into an RPM and `Launcher` spins to it.
3. Feeding starts only when `Robot.readyToFeed()` is true: flywheels at speed, turret (or chassis) aimed, and the gates open (they are closed the rest of the time).

## Bring-up order (robot RAISED, wheels off the ground)
Run `TEST SUITE` and go through it in order: drive wheels, intake and feeder, color sorter, gates, launcher, flower arm, Limelight, odometry (push 24 in and compare with a tape measure), shot table. Then run `AUTO Red` / `AUTO Blue` slowly with no balls, then with balls.

## Not part of the code
`libs/` and `TeamCode/lib/` are from the FTC template (signing key and the annotation processor the build needs). Do not delete.
