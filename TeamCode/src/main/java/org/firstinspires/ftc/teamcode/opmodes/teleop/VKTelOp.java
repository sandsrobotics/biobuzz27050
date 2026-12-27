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
 *                       blocker opens, wait FIRE_DELAY_S, feed for ShotConfig.BURST_SECONDS, blocker closes.
 *                       It does not wait for the flywheels or the aim. Tap again to cancel.
 *                       TOO CLOSE (under ShotConfig.MIN_SHOT_DISTANCE_IN): the tap is refused with a long rumble,
 *                       and a burst already running stops (blocker closes) the moment you get that close.
 *   (No left-bumper blocker button: the blocker only opens during a shot.)
 *   RIGHT BUMPER ...... intake on / off
 *   X ................. turret auto aim on / off (starts ON). OFF: shooting no longer waits for the aim.
 *                       Turning it back ON re-finds the hive: if the aim drifts, tap X twice.
 *   LEFT TRIGGER + RIGHT STICK X .. auto aim OFF: turn the turret by hand (the chassis does not turn)
 *   Y ................. other hive cell is up (as before): the turret switches cells. Each cell keeps
 *                       its own camera-learned spot, so switching back and forth stays accurate.
 *   A ................. drive to the shooting spot (keeps the robot's heading: the turret aims)
 *   D-PAD DOWN ........ drive to park
 *   BACK .............. tap = drive to the start spot; HOLD 1 s = reset the pose to the start spot
 *   Driving: a short stick touch right after A / D-pad down / Back does not cancel the drive (0.5 s);
 *   after that, pushing a stick takes over.
 *
 * START WITH THE TURRET POINTING STRAIGHT AHEAD. The turret only moves after PLAY.
 * If the turret servos are not in the configuration, this works exactly like MatchTeleOp (chassis aiming).
 */
@TeleOp(name = "VKTelOp", group = "1 Match")
public final class VKTelOp extends OpMode {
    private static final double TELEMETRY_PERIOD_S = 0.2;
    private static final double AUTO_DRIVE_TIMEOUT_S = 8.0;
    private static final long AUTO_POSE_MAX_AGE_MS = 10 * 60 * 1000;
    private static final double SECONDS_OF_INTAKE_FOR_4_BALLS = 2.5;   // GUESS: there is no ball sensor
    private static final double AUTO_DRIVE_GRACE_S = 0.5;   // sticks can't cancel an auto drive this soon (thumb leaving the stick)
    private static final double BACK_HOLD_S = 1.0;          // hold Back this long = reset pose instead of driving
    /** After the tap: blocker opens, then the feed starts this much later (blocker fully open, flywheels settled). */
    private static final double FIRE_DELAY_S = 1.0;

    private Robot robot;
    private Controls controls;
    private ManualPathDrive pathDrive;           // A / D-pad down / Back: same waypoint driver as the match auto
    private boolean blue;
    private boolean farUp;                       // which of our two cells we think is up
    private boolean flowerArmDown;
    private boolean intakeOn;
    private boolean autoDriving, poseCarriedOver, wasReady;
    private boolean backWasHeld, backResetDone;
    private boolean bursting, burstFeeding;      // one tap = one burst: spin up, aim, open the gates, feed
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
    private double loopMs;                       // last loop time, for telemetry

    // =================================================== INIT ===================================================
    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(200);
        controls = new Controls(gamepad1);   // right trigger shoots, right bumper = intake
        poseCarriedOver = MatchState.fresh(AUTO_POSE_MAX_AGE_MS);
        if (poseCarriedOver) { blue = MatchState.blue; farUp = MatchState.farCellUp; }
        MatchState.clear(); // consume only a pose saved by the preceding AUTO
        buildRobot();
        turret = new Turret(hardwareMap);
    }

    private void buildRobot() {
        robot = new Robot(hardwareMap, blue, Constants.create(hardwareMap));
        if (poseCarriedOver && MatchState.blue == blue) {
            robot.follower.setPose(new Pose(MatchState.x, MatchState.y, MatchState.headingRadians));
        } else {
            robot.follower.setPose(MovePaths.pose(blue, FieldConfig.START));
        }
        robot.follower.update();
        pathDrive = new ManualPathDrive(robot.follower, blue);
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
        if (telemetryTimer.seconds() > TELEMETRY_PERIOD_S) {
            telemetryTimer.reset();
            telemetry.addData("Alliance", blue ? "BLUE" : "RED");
            telemetry.addLine("D-pad left = RED, D-pad right = BLUE");
            telemetry.addData("Start position", poseCarriedOver ? "carried over from the auto" : "default start corner");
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
        robot.update();
        double dt = loopTimer.seconds();
        loopTimer.reset();
        loopMs = dt * 1000.0;

        readOneShotButtons();
        robot.aimAt(farUp);
        aimTurret(dt);
        handleAutomaticDrives();
        drive();
        runShooter(dt);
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
        else if (wantStart) startAutoDrive(Move.line("to start spot", redFrame(), FieldConfig.START, 1.0), "to the start spot");
    }

    /** Back: true once when released before BACK_HOLD_S. Held that long instead resets the pose (once per hold). */
    private boolean backTapped() {
        boolean held = controls.backHeld();
        if (held && !backWasHeld) { backTimer.reset(); backResetDone = false; }
        boolean tapped = !held && backWasHeld && backTimer.seconds() < BACK_HOLD_S;
        if (held && !backResetDone && backTimer.seconds() >= BACK_HOLD_S) {
            if (autoDriving) { pathDrive.stop(); autoDriving = false; }
            robot.follower.setPose(MovePaths.pose(blue, FieldConfig.START));
            backResetDone = true;
            controls.rumble(300);
            status = String.format("pose reset to the start spot (%.0f, %.0f, %.0f)",
                    FieldConfig.START[0], FieldConfig.START[1], FieldConfig.START[2]);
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

    /** The shared TeleOp shooting spot (red frame), keeping our current heading: the turret does the aiming. */
    private double[] shootingSpot() {
        double[] spot = FieldConfig.MID_SPOT.clone();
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
        updateBurst();
        boolean shooting = bursting;
        boolean feeding = bursting && burstFeeding;
        double intakePower = intakeOn || feeding ? AutoConfig.INTAKE_POWER : 0.0;
        boolean ready = robot.readyToOpenGate() && !robot.tooCloseToShoot();   // flywheels at speed, aimed, far enough (rumble only)
        robot.shootGate(shooting, shooting);                        // blocker open for the whole burst, closed otherwise
        robot.drive(true, intakePower, feeding ? ShotConfig.TRANSFER_RPM : 0.0);   // flywheels always at shot speed

        if (ready && !wasReady) controls.rumble(120);
        wasReady = ready;
        if (feeding) intakeSeconds = 0.0;
        else if (intakePower > 0) intakeSeconds += dt;
        report(shooting, ready, feeding, intakeSeconds > SECONDS_OF_INTAKE_FOR_4_BALLS);
    }

    /**
     * ONE TAP = ONE BURST: blocker opens, FIRE_DELAY_S later the intake feeds for ShotConfig.BURST_SECONDS so every
     * ball goes out, then the blocker closes. No waiting on the flywheels (always spinning) or the aim. Tap again to cancel.
     */
    private void updateBurst() {
        boolean tapped = controls.shootBurst();
        boolean tooClose = robot.tooCloseToShoot();
        if (tapped && bursting) { bursting = false; burstFeeding = false; status = "burst cancelled"; return; }
        if (tapped && tooClose) { controls.rumble(500); status = "NO SHOT: " + tooCloseText(); return; }
        if (tapped) { bursting = true; burstFeeding = false; burstClock.reset(); status = "burst: opening blocker"; }
        if (!bursting) return;
        if (tooClose) { bursting = false; burstFeeding = false; controls.rumble(500); status = "burst STOPPED: " + tooCloseText(); return; }
        if (!burstFeeding) {
            if (burstClock.seconds() >= FIRE_DELAY_S) { burstFeeding = true; burstClock.reset(); status = "burst: FIRING"; }
        } else if (burstClock.seconds() >= ShotConfig.BURST_SECONDS) {
            bursting = false; burstFeeding = false; status = "driving";    // blocker closes, intake stops
        }
    }

    private String tooCloseText() {
        return String.format("too close (%.1f in, need %.1f): back up", robot.shotDistance(), ShotConfig.MIN_SHOT_DISTANCE_IN);
    }

    // =================================================== helpers ===================================================
    /** Our pose in the RED frame (the route is written once, in red coordinates). */
    private double[] redFrame() {
        Pose p = robot.follower.pose();
        return new double[] {FieldConfig.rotX(blue, p.x()), FieldConfig.rotY(blue, p.y()),
                FieldConfig.rotHeading(blue, Math.toDegrees(p.heading()))};
    }

    private void report(boolean shooting, boolean ready, boolean feeding, boolean tooManyBalls) {
        if (telemetryTimer.seconds() < TELEMETRY_PERIOD_S) return;
        telemetryTimer.reset();
        Pose p = robot.follower.pose();
        robot.faults.show(telemetry);
        telemetry.addData("READY TO SHOOT", ready ? "YES" : robot.tooCloseToShoot() ? "NO - TOO CLOSE, back up" : "no");
        telemetry.addData("Shot", feeding ? String.format("FIRING (%.1f s left, gates open)", Math.max(0.0, ShotConfig.BURST_SECONDS - burstClock.seconds())) : shooting ? String.format("opening blocker (fires in %.1f s)", Math.max(0.0, FIRE_DELAY_S - burstClock.seconds())) : "-");
        telemetry.addData("Distance / target RPM", "%.1f in / %.0f RPM (actual %.0f, %.0f)",
                robot.shotDistance(), robot.targetRpm(), robot.launcher.rpm1(), robot.launcher.rpm2());
        telemetry.addData("Aiming at", "%s cell (Y flips it)", farUp ? "FAR" : "NEAR");
        if (turret.present()) {
            telemetry.addData("Turret", !turretAimOn ? "MANUAL (X = auto aim, hold LT + right stick turns it)"
                    : !aim().cameraConfirmed() ? "aiming from the FIELD MAP (camera hasn't seen the cell yet)"
                    : aim().seenWithin(CAMERA_RECENT_S) ? String.format("LOCKED on the cell (camera error %.1f deg)", aim().cameraErrorDeg())
                    : "HOLDING (cell out of view, following odometry)");
            telemetry.addData("Turret angle / target", "%.1f / %.1f deg (off by %.1f, shoots under %.1f)",
                    turret.angle(), turret.target(), turretOffDeg(), TurretConfig.SHOOT_TOLERANCE_DEG);
            telemetry.addData("Hive webcam", "%s, %s; tags seen: %s", webcam.status(), webcamCell(), webcam.tagsSeen());
            telemetry.addData("Aim spot", aim().debugSpot());
            telemetry.addData("Aim frames", aim().debugFrames());
        } else {
            telemetry.addData("Aim error", "%.1f deg; front of robot to target (no turret)", robot.aimErrorDegrees());
        }
        telemetry.addData("Flower arm", robot.flowerArm.position());
        telemetry.addData("Color sorter", "%s / %s => %s", robot.colorSorter.topSeen(),
                robot.colorSorter.bottomSeen(), robot.colorSorter.status());
        telemetry.addData("Doing", status);
        if (autoDriving) telemetry.addData("Drive target", pathDrive.targetLabel());
        telemetry.addData("Loop time", "%.0f ms%s", loopMs, loopMs > 40 ? "  (SLOW: buttons and shots will feel laggy)" : "");
        telemetry.addData("Position", "%.1f, %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        if (tooManyBalls) telemetry.addLine("!! maybe holding MORE THAN 4 BALLS (rule G407): shoot or reverse");
        PanelsRobotView.publishMatch(blue ? "Blue" : "Red", p, farUp);
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.shutdown();
        }
        if (webcam != null) webcam.close();
    }
}
