package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.opmodes.auto.ManualPathDrive;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute.Move;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute;
import org.firstinspires.ftc.teamcode.opmodes.auto.MovePaths;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PanelsRobotView;
import org.firstinspires.ftc.teamcode.robot.LoopTimer;
import org.firstinspires.ftc.teamcode.robot.MatchState;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.TurretAim;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveWebcam;

/**
 * VK TELEOP: the match TeleOp (MatchTeleOp, button map: Controls.java) plus TURRET AUTO AIM.
 *
 * The TURRET does the aiming, so the driver does NOT have to face the hive: the Logitech webcam ("camera")
 * on the turret finds the up cell's AprilTags, and TurretAim keeps the turret on that cell from odometry
 * while you drive, strafe and turn (even when the tags are out of view). Before the camera has seen the
 * cell, the turret aims at the cell's spot from the field map. Settings: config/TurretConfig and VisionConfig.
 *
 *   RIGHT TRIGGER ..... SHOOT. The flywheels are ALWAYS spinning at the shot-table speed, so one tap just runs:
 *                       blocker opens, wait FIRE_DELAY_S, feed, and the blocker SHUTS BLOCKER_OPEN_S after it opened.
 *                       The intake + transfer run for the WHOLE burst (from the tap). It does not wait for the aim.
 *                       If the flywheels dip, the burst runs longer (ShotConfig.FEED_PAUSE_DROP_RPM). Tap again to cancel.
 *                       TOO CLOSE (under ShotConfig.MIN_SHOT_DISTANCE_IN): the tap is refused with a long rumble,
 *                       and a burst already running stops (blocker closes) the moment you get that close.
 *   (No left-bumper blocker button: the blocker only opens during a shot.)
 *   RIGHT BUMPER ...... intake on / off (starts ON)
 *   X ................. turret auto aim on / off (starts ON). OFF: shooting no longer waits for the aim.
 *                       Turning it back ON re-finds the hive: if the aim drifts, tap X twice.
 *   LEFT TRIGGER + RIGHT STICK X .. auto aim OFF: turn the turret by hand (the chassis does not turn)
 *   Y ................. other hive cell is up (as before): the turret switches cells. Each cell keeps
 *                       its own camera-learned spot, so switching back and forth stays accurate.
 *   A ................. drive to the shooting spot IN FRONT OF THE CELL THAT IS UP (Y flips the cell; keeps the
 *                       robot's heading: the turret aims)
 *   D-PAD DOWN ........ drive to park
 *   BACK .............. tap = drive to the start spot; HOLD 1 s = reset the pose to the start spot
 *   IN INIT: D-pad left/right = RED/BLUE, D-pad down/up = AUDIENCE/SCORING side start. The pose starts at
 *                       that side's FieldConfig start spot (unless a fresh pose came over from the auto and
 *                       you don't press a side). Back uses the chosen side's start spot too.
 *   Driving: a short stick touch right after A / D-pad down / Back does not cancel the drive (0.5 s);
 *   after that, pushing a stick takes over.
 *
 * START WITH THE TURRET POINTING STRAIGHT AHEAD. The turret only moves after PLAY.
 * If the turret servos are not in the configuration, this works exactly like MatchTeleOp (chassis aiming).
 */
@TeleOp(name = "VKTelOp", group = "1 Match")
public final class VKTelOp extends OpMode {
    private static final double TELEMETRY_PERIOD_S = 0.25;
    /** Shows where each loop's time goes (avg / worst per part). Turn off once the loop is fast enough. */
    private static final boolean SHOW_LOOP_TIMING = true;
    /** Draws the robot + hive cells on the Panels field view (part of the telemetry time). Off to save loop time. */
    private static final boolean SHOW_PANELS_FIELD = true;
    private static final double AUTO_DRIVE_TIMEOUT_S = 8.0;
    private static final long AUTO_POSE_MAX_AGE_MS = 10 * 60 * 1000;
    private static final double SECONDS_OF_INTAKE_FOR_4_BALLS = 2.5;   // GUESS: there is no ball sensor
    private static final double AUTO_DRIVE_GRACE_S = 0.5;   // sticks can't cancel an auto drive this soon (thumb leaving the stick)
    private static final double BACK_HOLD_S = 1.0;          // hold Back this long = reset pose instead of driving
    /** After the tap: blocker opens, then the feed starts this much later (blocker fully open, flywheels settled). */
    private static final double FIRE_DELAY_S = 1.0;
    /** The blocker shuts (and the burst ends) this long after the tap opened it. */
    private static final double BLOCKER_OPEN_S = 2.0;

    private Robot robot;
    private Controls controls;
    private ManualPathDrive pathDrive;           // A / D-pad down / Back: same waypoint driver as the match auto
    private boolean blue;
    /** Start side: false = AUDIENCE wall, true = SCORING (rear) wall. Static: remembered between runs. */
    private static boolean scoringSide;
    private boolean farUp;                       // which of our two cells we think is up
    private boolean flowerArmDown;
    private boolean intakeOn = true;            // intake runs from PLAY; right bumper toggles it
    private boolean autoDriving, poseCarriedOver, wasReady;
    private boolean backWasHeld, backResetDone;
    private boolean bursting, burstFeeding;      // one tap = one burst: spin up, aim, open the gates, feed
    private boolean feedPaused;                  // flywheels recovering after a ball: hold the next one
    private double burstFedSeconds;              // feeding time so far (pauses don't count)
    private String status = "driving";
    private double intakeSeconds;                // since the last shot, for the "too many balls" warning

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();
    private final ElapsedTime autoDriveTimer = new ElapsedTime();
    private final ElapsedTime burstClock = new ElapsedTime();
    private final ElapsedTime backTimer = new ElapsedTime();

    // turret auto aim
    /** A recent camera frame must agree the turret is on the cell; older than this, odometry alone decides. */
    private static final double CAMERA_RECENT_S = 0.5;
    private Turret turret;
    private HiveWebcam webcam;
    private final TurretAim aimNear = new TurretAim(), aimFar = new TurretAim();   // one learned spot per cell
    private boolean turretAimOn = true;
    private boolean tooManyBalls, ready;

    // loop timing: Robot.update()'s parts first, then ours
    private static final int T_INPUT = Robot.TIMER_SECTIONS.length, T_TURRET = T_INPUT + 1,
            T_DRIVE = T_INPUT + 2, T_SHOOTER = T_INPUT + 3, T_TELEMETRY = T_INPUT + 4;
    private final LoopTimer timer = new LoopTimer(Robot.TIMER_SECTIONS[0], Robot.TIMER_SECTIONS[1],
            Robot.TIMER_SECTIONS[2], Robot.TIMER_SECTIONS[3], Robot.TIMER_SECTIONS[4],
            "buttons", "turret + webcam", "drive", "shooter", "telemetry");

    // =================================================== INIT ===================================================
    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(250);
        controls = new Controls(gamepad1);   // right trigger shoots, right bumper = intake
        poseCarriedOver = MatchState.fresh(AUTO_POSE_MAX_AGE_MS);
        if (poseCarriedOver) { blue = MatchState.blue; farUp = MatchState.farCellUp; }
        MatchState.clear(); // consume only a pose saved by the preceding AUTO
        buildRobot();
        turret = new Turret(hardwareMap);
    }

    private void buildRobot() {
        // false = color sorter off: color1/color2 are not responding. Remove it to sort again.
        robot = new Robot(hardwareMap, blue, Constants.create(hardwareMap), false);
        if (poseCarriedOver && MatchState.blue == blue) {
            robot.follower.setPose(new Pose(MatchState.x, MatchState.y, MatchState.headingRadians));
        } else {
            robot.follower.setPose(startPose());
        }
        robot.follower.update();
        pathDrive = new ManualPathDrive(robot.follower, blue);
        robot.timeWith(timer);
        if (webcam != null) webcam.close();
        webcam = new HiveWebcam(hardwareMap, !blue);
        seedBothCells();
    }

    @Override
    public void init_loop() {
        robot.update();
        boolean wantBlue = controls.chooseBlue() || (blue && !controls.chooseRed());
        if (wantBlue != blue) {                  // alliance changed: rebuild cleanly for the other side
            blue = wantBlue;
            poseCarriedOver = false;
            robot.shutdown();
            buildRobot();
        }
        boolean wantScoring = controls.chooseScoringStart() || (scoringSide && !controls.chooseAudienceStart());
        if (wantScoring != scoringSide || (poseCarriedOver && (controls.chooseScoringStart() || controls.chooseAudienceStart()))) {
            scoringSide = wantScoring;           // side picked: use that side's start spot, not the auto's pose
            poseCarriedOver = false;
            robot.follower.setPose(startPose());
            robot.follower.update();
        }
        if (telemetryTimer.seconds() > TELEMETRY_PERIOD_S) {
            telemetryTimer.reset();
            telemetry.addData("Alliance", blue ? "BLUE" : "RED");
            telemetry.addLine("D-pad left = RED, D-pad right = BLUE");
            telemetry.addLine("D-pad down = AUDIENCE side start, D-pad up = SCORING side start");
            double[] s = startRed();
            telemetry.addData("Start position", poseCarriedOver ? "carried over from the auto (press a side to override)"
                    : String.format("%s side: x=%.1f y=%.1f heading=%.0f", scoringSide ? "SCORING" : "AUDIENCE",
                    FieldConfig.rotX(blue, s[0]), FieldConfig.rotY(blue, s[1]), FieldConfig.rotHeading(blue, s[2])));
            Pose now = robot.follower.pose();
            telemetry.addData("Pose now", "x=%.1f y=%.1f heading=%.0f", now.x(), now.y(), Math.toDegrees(now.heading()));
            telemetry.addData("Pinpoint", robot.pinpoint.summary());
            webcam.update(webcamCell());     // keeps "Hive tags seen" live
            telemetry.addData("Turret", turret.present() ? "found - point it STRAIGHT AHEAD (it moves at PLAY)"
                    : "NOT FOUND (" + TurretConfig.RIGHT_SERVO + " / " + TurretConfig.LEFT_SERVO + "): turn the robot to aim");
            telemetry.addData("Hive webcam", webcam.status() + ", tags seen: " + webcam.tagsSeen());
            telemetry.addData("Flower arm", robot.flowerArm.position());
            robot.faults.show(telemetry);
        }
    }

    @Override
    public void start() {
        loopTimer.reset();
        turret.resetClock();
    }

    // =================================================== LOOP ===================================================
    @Override
    public void loop() {
        timer.start();
        robot.update();
        double dt = loopTimer.seconds();
        loopTimer.reset();

        readOneShotButtons();
        robot.aimAt(farUp);
        timer.mark(T_INPUT);
        aimTurret(dt);
        timer.mark(T_TURRET);
        handleAutomaticDrives();
        drive();
        timer.mark(T_DRIVE);
        runShooter(dt);
        timer.mark(T_SHOOTER);
        report();
        timer.mark(T_TELEMETRY);
    }

    // =================================================== TURRET ===================================================
    /** The webcam's name for the cell we aim at: the rear cell is the SCOREBOARD one. */
    private HiveWebcam.Cell webcamCell() {
        return FieldConfig.isRear(blue, farUp) ? HiveWebcam.Cell.SCOREBOARD : HiveWebcam.Cell.AUDIENCE;
    }

    /** The aim for the cell we're shooting at. */
    private TurretAim aim() { return farUp ? aimFar : aimNear; }

    /** Start both cells from their spots on the field map; the camera replaces each once it sees its tags. */
    private void seedBothCells() {
        double[] near = FieldConfig.cell(blue, false), far = FieldConfig.cell(blue, true);
        aimNear.seed(near[0], near[1]);
        aimFar.seed(far[0], far[1]);
    }

    /**
     * Y switched cells. If the camera has never seen the new cell, start it from the field map moved by the
     * correction the camera found for the old cell (odometry drift is the same for both), not the raw map.
     */
    private void onCellSwitched() {
        TurretAim to = aim(), from = farUp ? aimNear : aimFar;
        if (to.cameraConfirmed() || !from.cameraConfirmed()) return;
        double[] mapFrom = FieldConfig.cell(blue, !farUp), mapTo = FieldConfig.cell(blue, farUp);
        to.seed(mapTo[0] + from.cellX() - mapFrom[0], mapTo[1] + from.cellY() - mapFrom[1]);
    }

    /** Every loop: learn the cell's spot, point the turret at it, and tell the robot whether it is on target. */
    private void aimTurret(double dt) {
        if (controls.turretAimToggle()) {
            turretAimOn = !turretAimOn;
            if (turretAimOn) seedBothCells();    // back ON = forget the old spots and find the hive again
        }

        // Both cells follow the pose; only the cell we're aiming at gets the camera's frames.
        Pose p = robot.follower.pose();
        double heading = Math.toDegrees(p.heading());
        HiveWebcam.Target frame = webcam.update(webcamCell());
        aimNear.update(robot.nowMs(), p.x(), p.y(), heading, turret.angle(), turret.target(), farUp ? null : frame);
        aimFar.update(robot.nowMs(), p.x(), p.y(), heading, turret.angle(), turret.target(), farUp ? frame : null);
        TurretAim aim = aim();
        if (turretAimOn) {
            if (aim.hasCell()) turret.setTarget(aim.turretTarget());
        } else {
            double t = turret.target();
            if (controls.turretByHand()) t += controls.turretStick() * TurretConfig.NUDGE_DEG_PER_SEC * dt;
            turret.setTarget(t);
        }
        turret.update();

        if (!turret.present()) {
            robot.useTurretAim(null);          // no turret: the chassis must face the cell, as in MatchTeleOp
        } else if (!turretAimOn) {
            robot.useTurretAim(true);          // aiming by hand: don't hold the shot back
        } else {
            // The spot is already the camera's average, so the turret pointing at it IS aimed. (Checking each
            // single noisy frame too held the shot back.)
            robot.useTurretAim(aim.hasCell() && turretOffDeg() < TurretConfig.SHOOT_TOLERANCE_DEG);
        }
    }

    /** How far the turret still is from pointing at the cell's spot, degrees. */
    private double turretOffDeg() {
        TurretAim aim = aim();
        return aim.hasCell() ? Math.abs(aim.turretTarget() - turret.angle()) : Double.POSITIVE_INFINITY;
    }

    /** Left trigger held with auto aim off: the right stick turns the turret instead of the robot. */
    private boolean rightStickTurnsTurret() {
        return !turretAimOn && turret.present() && controls.turretByHand();
    }

    private double chassisTurn() {
        return rightStickTurnsTurret() ? 0.0 : controls.turn();
    }

    private void readOneShotButtons() {
        if (controls.otherHiveUp()) { farUp = !farUp; onCellSwitched(); }
        if (controls.flowerArmToggle()) flowerArmDown = !flowerArmDown;
        if (controls.intakeToggle()) intakeOn = !intakeOn;
        robot.flowerArm.setDown(flowerArmDown);
    }

    /**
     * A = go to the shooting spot, D-pad down = park, Back tap = go to the start spot, Back held 1 s = reset
     * the pose there. Pushing a stick cancels an automatic drive (after the first AUTO_DRIVE_GRACE_S).
     */
    private void handleAutomaticDrives() {
        boolean wantShootSpot = controls.goToShootingSpot();    // read every loop so the button memory stays right
        boolean wantPark = controls.park();
        boolean wantStart = backTapped();
        if (autoDriving) {
            boolean steering = autoDriveTimer.seconds() > AUTO_DRIVE_GRACE_S
                    && Controls.isSteering(controls.forward(), controls.strafe(), chassisTurn());
            String end = steering ? "auto drive cancelled (stick pushed)"
                    : pathDrive.updateMove() ? "arrived"
                    : autoDriveTimer.seconds() > AUTO_DRIVE_TIMEOUT_S ? "auto drive gave up after " + AUTO_DRIVE_TIMEOUT_S + " s"
                    : null;
            if (end == null) return;
            pathDrive.stop();
            autoDriving = false;
            status = end;
        }
        if (wantShootSpot) startAutoDrive(Move.line("to shooting spot", redFrame(), shootingSpot(), 1.0), "to the shooting spot");
        else if (wantPark) startAutoDrive(MatchRoute.park(redFrame()), "parking");
        else if (wantStart) startAutoDrive(Move.line("to start spot", redFrame(), startRed(), 1.0), "to the start spot");
    }

    /** Back: true once when released before BACK_HOLD_S. Held that long instead resets the pose (once per hold). */
    private boolean backTapped() {
        boolean held = controls.backHeld();
        if (held && !backWasHeld) { backTimer.reset(); backResetDone = false; }
        boolean tapped = !held && backWasHeld && backTimer.seconds() < BACK_HOLD_S;
        if (held && !backResetDone && backTimer.seconds() >= BACK_HOLD_S) {
            if (autoDriving) { pathDrive.stop(); autoDriving = false; }
            robot.follower.setPose(startPose());
            backResetDone = true;
            controls.rumble(300);
            double[] s = startRed();
            status = String.format("pose reset to the %s start spot (%.0f, %.0f, %.0f)", scoringSide ? "scoring" : "audience",
                    FieldConfig.rotX(blue, s[0]), FieldConfig.rotY(blue, s[1]), FieldConfig.rotHeading(blue, s[2]));
        }
        backWasHeld = held;
        return tapped;
    }

    private void startAutoDrive(Move move, String label) {
        pathDrive.begin(move);
        autoDriving = true;
        status = label;
        autoDriveTimer.reset();
    }

    /**
     * The TeleOp shooting spot (red frame): MID_SPOT's distance from the HIVE, but straight in front of the cell
     * that is up (Y flips it). Keeps our current heading: the turret does the aiming.
     */
    private double[] shootingSpot() {
        double[] spot = FieldConfig.MID_SPOT.clone();
        spot[1] = FieldConfig.cell(false, farUp)[1];    // red frame: line up with the up cell
        if (turret.present()) {
            spot[2] = redFrame()[2];
        } else {                                        // no turret: the chassis must face the cell
            double[] cell = FieldConfig.cell(false, farUp); // route and spot are in the red coordinate frame
            spot[2] = Math.toDegrees(Math.atan2(cell[1] - spot[1], cell[0] - spot[0]));
        }
        return spot;
    }

    private void drive() {
        if (autoDriving) return;
        robot.follower.manual(controls.forward(), controls.strafe(), chassisTurn());
    }

    private void runShooter(double dt) {
        updateBurst(dt);
        boolean shooting = bursting;
        boolean feeding = bursting;                                 // intake + transfer run for the whole burst
        double intakePower = intakeOn || feeding ? AutoConfig.INTAKE_POWER : 0.0;
        ready = robot.readyToOpenGate() && !robot.tooCloseToShoot();   // flywheels at speed, aimed, far enough (rumble only)
        robot.shootGate(shooting, shooting);                        // blocker open for the whole burst, closed otherwise
        robot.drive(true, intakePower, feeding ? ShotConfig.TRANSFER_RPM : 0.0);   // flywheels always at shot speed

        if (ready && !wasReady) controls.rumble(120);
        wasReady = ready;
        if (feeding) intakeSeconds = 0.0;
        else if (intakePower > 0) intakeSeconds += dt;
        tooManyBalls = intakeSeconds > SECONDS_OF_INTAKE_FOR_4_BALLS;
    }

    /**
     * ONE TAP = ONE BURST: blocker opens, FIRE_DELAY_S later the intake feeds, and BLOCKER_OPEN_S after the tap
     * the blocker closes (also ends early after ShotConfig.BURST_SECONDS of feeding). No waiting on the aim. Each ball pulls the flywheels down, so the feed
     * pauses until they are back at speed (otherwise the last ball goes out slow and short). Tap again to cancel.
     */
    private void updateBurst(double dt) {
        boolean tapped = controls.shootBurst();
        boolean tooClose = robot.tooCloseToShoot();
        if (tapped && bursting) { bursting = false; burstFeeding = false; status = "burst cancelled"; return; }
        if (tapped && tooClose) { controls.rumble(500); status = "NO SHOT: " + tooCloseText(); return; }
        if (tapped) { bursting = true; burstFeeding = false; burstClock.reset(); status = "burst: opening blocker"; }
        if (!bursting) return;
        if (burstClock.seconds() >= BLOCKER_OPEN_S) {
            bursting = false; burstFeeding = false; feedPaused = false; status = "driving";    // blocker shuts
            return;
        }
        if (tooClose) { bursting = false; burstFeeding = false; controls.rumble(500); status = "burst STOPPED: " + tooCloseText(); return; }
        if (!burstFeeding) {
            if (burstClock.seconds() >= FIRE_DELAY_S) {
                burstFeeding = true; feedPaused = false; burstFedSeconds = 0.0; status = "burst: FIRING";
            }
            return;
        }
        double slowest = Math.min(robot.launcher.rpm1(), robot.launcher.rpm2());
        if (!feedPaused && slowest < robot.targetRpm() - ShotConfig.FEED_PAUSE_DROP_RPM) {
            feedPaused = true; status = "burst: waiting for flywheels";
        } else if (feedPaused && slowest >= robot.targetRpm() - ShotConfig.FEED_RESUME_RPM) {
            feedPaused = false; status = "burst: FIRING";
        }
        if (!feedPaused) burstFedSeconds += dt;
        if (burstFedSeconds >= ShotConfig.BURST_SECONDS) {
            bursting = false; burstFeeding = false; feedPaused = false; status = "driving";    // blocker closes, intake stops
        }
    }

    private String tooCloseText() {
        return String.format("too close (%.1f in, need %.1f): back up", robot.shotDistance(), ShotConfig.MIN_SHOT_DISTANCE_IN);
    }

    // =================================================== helpers ===================================================
    /** The chosen side's start spot, RED frame. */
    private static double[] startRed() { return FieldConfig.start(scoringSide); }

    /** The chosen side's start spot on the real field (rotated for blue). */
    private Pose startPose() { return MovePaths.pose(blue, startRed()); }

    /** Our pose in the RED frame (the route is written once, in red coordinates). */
    private double[] redFrame() {
        Pose p = robot.follower.pose();
        return new double[] {FieldConfig.rotX(blue, p.x()), FieldConfig.rotY(blue, p.y()),
                FieldConfig.rotHeading(blue, Math.toDegrees(p.heading()))};
    }

    /** Only what the driver needs during a match, a few times a second (each line costs loop time). */
    private void report() {
        if (telemetryTimer.seconds() < TELEMETRY_PERIOD_S) return;
        telemetryTimer.reset();
        robot.faults.show(telemetry);
        if (tooManyBalls) telemetry.addLine("!! maybe holding MORE THAN 4 BALLS (rule G407): shoot or reverse");
        telemetry.addData("READY", ready ? "YES" : robot.tooCloseToShoot() ? "NO - TOO CLOSE, back up" : "no");
        telemetry.addData("Doing", status);
        telemetry.addData("Shot", "%.0f in, %.0f RPM (now %.0f / %.0f)",
                robot.shotDistance(), robot.targetRpm(), robot.launcher.rpm1(), robot.launcher.rpm2());
        if (turret.present()) {
            telemetry.addData("Turret", "%s cell, %s", farUp ? "FAR" : "NEAR",
                    !turretAimOn ? "MANUAL (X = auto aim)"
                    : !aim().cameraConfirmed() ? "from field map"
                    : aim().seenWithin(CAMERA_RECENT_S) ? "LOCKED" : "holding (odometry)");
        } else {
            telemetry.addData("Aim error", "%.1f deg (no turret: face the cell)", robot.aimErrorDegrees());
        }
        if (SHOW_LOOP_TIMING) timer.show(telemetry);
        if (SHOW_PANELS_FIELD) PanelsRobotView.publishMatch(blue ? "Blue" : "Red", robot.follower.pose(), farUp);
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.shutdown();
        }
        if (webcam != null) webcam.close();
    }
}
