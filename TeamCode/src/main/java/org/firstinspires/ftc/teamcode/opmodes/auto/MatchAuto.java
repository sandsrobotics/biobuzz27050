package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.GateConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute.Pickup;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute.Step;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PanelsRobotView;
import org.firstinspires.ftc.teamcode.robot.MatchState;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.subsystems.CellTurret;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveCamera;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveState;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Deque;
import java.util.List;

/**
 * THE MATCH AUTO, for both start spots and both alliances. It has no fixed script: whenever it runs out of steps, plan()
 * looks at where the robot is, which cell is up, whether it is loaded and how much time is left, and picks the next job:
 *
 *   loaded  -> go to the cell that is UP (HiveState) and shoot. If the HIVE tips on the way, it turns round and re-plans.
 *   empty   -> the next pickup that still fits in the time (a FLOWER stop is shortened if needed)
 *   neither -> park
 *
 * So a missed tip, a partner's tip, a blocked path or a slow drive changes the plan instead of breaking it.
 *  - NEAR start (our GARDEN's wall: AutoRedAud, AutoBlueFar): shoots the preloads at once. NO AprilTags: the cell is
 *    counted and the turret aims from the field map. A shot is never skipped for not being "ready" (FORCE_SHOT_SECONDS).
 *  - FAR start (the other wall: AutoRedFar, AutoBlueAud): watches for the partner to tip the HIVE. Tipped = shoot the cell in
 *    front of it and carry on as above. Not tipped in time = drive round, shoot the near cell, park. A late tip on the way
 *    there still counts: it turns back and carries on.
 *  - FAR start: the gates open ONLY with the flywheels at speed and the turret on the cell. After SHOT_WAIT_SECONDS the shot is
 *    skipped; the robot is then still holding 4 balls (the limit), so it parks instead of collecting more.
 * PLACE THE ROBOT WITH THE TURRET POINTING STRAIGHT AHEAD. In INIT, gamepad X = DRIVE ONLY (no shooting, intake or arm).
 */
public abstract class MatchAuto extends OpMode {
    /** Seconds from arriving at a shooting spot to having shot, for planning. */
    private static final double SHOT_SECONDS = AutoConfig.FEED_SECONDS + 0.7;
    /** A pickup drive that ends further than this from its target didn't get there: somebody is in the way. */
    private static final double PICKUP_MISSED_IN = 6.0, PARK_MISSED_IN = 4.0;
    private static final int MAX_REPLANS = 4;
    private static final double FACE_CELL_ABOVE_DEG = 1.0;

    private final boolean blue, farStart;
    private final double[] startSpot;
    private final Deque<Step> steps = new ArrayDeque<>();
    private final List<Pickup> pickups = new ArrayList<>();
    private final ElapsedTime clock = new ElapsedTime(), stepClock = new ElapsedTime();
    private final ElapsedTime feedClock = new ElapsedTime(), slowClock = new ElapsedTime();

    private Robot robot;
    private PathDrive pathDrive;
    private CellTurret turret;
    private HiveState hive;

    private boolean started, finished, parking;
    protected boolean driveOnly;                 // no shooting, intake or arm (RouteOnlyAuto, or gamepad X in INIT)
    private boolean loaded = true;               // 4 balls on board (we start with the preloads)
    private boolean pickingUp;                   // the steps in progress end with 4 balls on board
    private boolean noTip;                       // FAR start: the partner never tipped, so this shot is the only one
    private boolean cantShoot;                   // a shot was skipped: stop trying, park
    private boolean stepStarted, feeding, aimFar;
    private boolean plannedFar;                  // the cell the current steps are for
    private int shots, tips, replans;
    private double intake, transferRpm;
    private boolean gateWanted;                  // set by shoot() every loop it runs; anything else = gates closed
    private boolean forced, feedPaused;          // NEAR start: shooting without "ready" / waiting for the flywheels
    private double fedSeconds, lastFeedMs, pausedAtMs;
    private String forcedWhy;                    // why the last forced shot wasn't "ready" (shown on the Driver Station)
    private double faceHeading = Double.NaN;     // red-frame heading the chassis must turn to for this shot; NaN = the turret reaches
    private String doing = "waiting for START";

    protected MatchAuto(boolean blue, boolean farStart) {
        this.blue = blue;
        this.farStart = farStart;
        startSpot = farStart ? FieldConfig.START_FAR : FieldConfig.START;
    }

    // =================================================== INIT ===================================================
    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(200);
        robot = new Robot(hardwareMap, blue, Constants.createWithCaps(hardwareMap,
                AutoConfig.MAX_VELOCITY, AutoConfig.MAX_DECELERATION), false);
        pathDrive = new PathDrive(robot.follower, blue);
        turret = new CellTurret(hardwareMap, blue);
        turret.useCamera = farStart;             // NEAR start: no AprilTags
        hive = new HiveState(blue, false);       // the near cell is up before every match (manual 10.3.1)
        robot.follower.setPose(MovePaths.pose(blue, startSpot));
        robot.follower.update();
    }

    @Override
    public void init_loop() {
        robot.update();
        turret.lookOnly();
        Pose start = MovePaths.pose(blue, startSpot);
        hive.learnBeforeMatch(turret.webcam(), robot.camera, new double[] {start.x(), start.y()});
        if (gamepad1 != null && gamepad1.xWasPressed()) driveOnly = !driveOnly;
        if (slowClock.seconds() < 0.25) return;  // I2C status read: a few times a second only
        slowClock.reset();
        telemetry.addData("Place robot", "%s, back to the %s wall, facing the HIVE (x=%.1f y=%.1f heading=%.0f)", blue ? "BLUE" : "RED",
                blue == farStart ? "AUDIENCE" : "FAR (scoring table)", start.x(), start.y(), Math.toDegrees(start.heading()));
        if (wrongEnd()) telemetry.addLine("!! The camera sees the OTHER cell: is the robot at the right start?");
        telemetry.addData("Mode (X changes it)", driveOnly ? "DRIVE ONLY: no shooting" : "MATCH");
        telemetry.addData("Auto will start", robot.pinpoint.ready() ? "YES" : "NO - fix the Pinpoint first");
        telemetry.addData("Pinpoint", robot.pinpoint.summary());
        telemetry.addData("Turret", turret.present() ? "found - point it STRAIGHT AHEAD" : "NOT FOUND: the whole robot will turn to aim");
        telemetry.addData("Hive webcam", turret.cameraStatus());
        telemetry.addData("Cells", hive.heights(turret.webcam()));
        robot.faults.show(telemetry);
    }

    /** Only the cell at the other end is in view: the robot is probably at the wrong start. */
    private boolean wrongEnd() {
        return turret.webcam().looks(hive.cell(!farStart)) != null && turret.webcam().looks(hive.cell(farStart)) == null;
    }

    @Override
    public void start() {
        if (!robot.pinpoint.ready()) {           // the device identity or sensor status is unusable
            doing = "BLOCKED: Pinpoint " + robot.pinpoint.fault();
            finished = true;
            return;
        }
        started = true;
        turret.start();
        robot.follower.setPose(MovePaths.pose(blue, startSpot));
        robot.follower.update();                 // sync the localizer pose before the first follower path
        // The nearest balls first. The FAR start leaves the GARDEN to a partner on the NEAR start.
        pickups.addAll(farStart ? Arrays.asList(Pickup.REAR_FLOWER)
                : Arrays.asList(Pickup.GARDEN, Pickup.REAR_FLOWER));
        clock.reset();
    }

    // =================================================== LOOP ===================================================
    @Override
    public void loop() {
        robot.update();
        gateWanted = false;
        transferRpm = 0;
        intake = 0;
        if (started) {
            // Only the FAR start needs the AprilTags (to see the partner's tip). The NEAR start counts its own balls.
            if (farStart && hive.update(robot.nowMs(), seeUpCell())) tips++;
            if (!feeding) aimFar = hive.farUp();
            aimTurret();
        }
        if (started && !finished) {
            // Loaded and on the way to (or waiting at) a cell that just went down: think again.
            if (loaded && !feeding && !parking && stepStarted && aimFar != plannedFar && replans < MAX_REPLANS) {
                replans++;
                pathDrive.stop();                // or the old drive would carry on underneath the new plan
                steps.clear();
                stepStarted = false;
            }
            if (steps.isEmpty()) plan();
            if (!steps.isEmpty()) {
                Step step = steps.peek();
                boolean first = !stepStarted;
                if (first) { stepClock.reset(); stepStarted = true; doing = step.label; }
                if (run(step, first)) { steps.poll(); stepStarted = false; }
            }
        }
        robot.aimAt(aimFar);
        robot.shootGate(gateWanted, forced);
        robot.drive(started && !driveOnly, driveOnly ? 0 : intake, transferRpm);
        report();
    }

    /** What the cameras say about the HIVE this loop. (Overridden by the laptop simulator.) */
    protected HiveCamera.Up seeUpCell() { return hive.look(turret.webcam(), robot.camera); }

    // =================================================== PLANNING ===================================================
    private void plan() {
        if (pickingUp) { pickingUp = false; loaded = true; }
        double[] at = MovePaths.redFrame(blue, robot.follower.pose());
        double left = AutoConfig.PARKED_BY_SECONDS - clock.seconds();
        if (parking) {
            if (pathDrive.missedBy() <= PARK_MISSED_IN || left < 2) { finish(); return; }
            steps.add(Step.dwell("park is blocked: waiting", 0.5, 0, false));       // somebody is in the way: try again from here
            steps.add(Step.drive("parking", MatchRoute.toPark(at), 0, false));
            return;
        }
        boolean far = hive.farUp();
        plannedFar = far;

        if (loaded && !cantShoot) {
            double wait = AutoConfig.WAIT_FOR_PARTNER_TIP_SECONDS - clock.seconds();
            if (farStart && shots == 0 && !far && wait > 0) { steps.add(Step.waitForTip(wait)); return; }
            if (shots == 0) noTip = farStart && !far;
            boolean here = placedFacingCell() || canShootFrom(at, far);   // preload: from the start spot
            List<MatchRoute.Move> path = MatchRoute.toShot(at, far);
            double[] spot = here ? at : path.get(path.size() - 1).to;
            if ((here ? 0 : MatchRoute.seconds(path)) + SHOT_SECONDS + parkSeconds(spot) <= left) {
                if (!here) steps.add(Step.drive("to the " + (far ? "far" : "near") + " cell", path, 0, false));
                steps.add(Step.shoot("shooting at the " + (far ? "far" : "near") + " cell"));
                return;
            }
        } else if (!loaded && !(noTip && AutoConfig.PARK_AFTER_NO_TIP_SHOT)) {
            while (!pickups.isEmpty()) {
                Pickup next = pickups.remove(0);
                double spare = left - secondsWithout(next, at, far);
                boolean garden = next == Pickup.GARDEN;
                if (spare < (garden ? 0 : AutoConfig.FLOWER_DWELL_MIN_SECONDS)) continue;   // doesn't fit: try the next one
                steps.addAll(MatchRoute.pickup(next, at, Math.min(spare, AutoConfig.FLOWER_DWELL_SECONDS)));
                pickingUp = true;
                return;
            }
        }
        parking = true;
        steps.add(Step.drive("parking", MatchRoute.toPark(at), 0, false));
    }

    /** Seconds for: this pickup (without the time sitting at a FLOWER), shooting the load, and parking. */
    private static double secondsWithout(Pickup what, double[] at, boolean far) {
        List<MatchRoute.Move> toShot = MatchRoute.toShot(MatchRoute.endOf(what), far);
        return MatchRoute.secondsFor(MatchRoute.pickup(what, at, 0)) + MatchRoute.seconds(toShot) + SHOT_SECONDS
                + parkSeconds(toShot.get(toShot.size() - 1).to);
    }

    private static double parkSeconds(double[] from) { return MatchRoute.seconds(MatchRoute.toPark(from)); }

    /** In front of that cell, at a sensible distance, and the turret can turn to it: no need to drive. */
    private boolean canShootFrom(double[] at, boolean far) {
        double[] cell = FieldConfig.cell(false, far);
        double out = far ? at[1] - cell[1] : cell[1] - at[1], side = Math.abs(at[0] - cell[0]), range = Math.hypot(out, side);
        double right = at[2] - Math.toDegrees(Math.atan2(cell[1] - at[1], cell[0] - at[0]));
        right = ((right % 360) + 540) % 360 - 180;
        return out >= side && range >= ShotConfig.MIN_SHOT_DISTANCE_IN + 3 && range <= 50 && (!turret.present() || turret.reaches(right));
    }

    // =================================================== DOING ===================================================
    private boolean run(Step step, boolean first) {
        robot.flowerArm.setDown(step.flowerArmDown && !driveOnly);
        intake = step.intake;
        switch (step.kind) {
            case DRIVE: return drive(step, first);
            case SHOOT: return shoot(first);
            case WAIT_FOR_TIP: return stepClock.seconds() >= step.seconds;      // a tip re-plans at once (see loop)
            default: return driveOnly || stepClock.seconds() >= step.seconds;
        }
    }

    private boolean drive(Step step, boolean first) {
        if (first) pathDrive.begin(step.path);
        if (!pathDrive.updateMove()) return false;
        if (pickingUp && pathDrive.missedBy() > PICKUP_MISSED_IN) {   // never got there: forget this pickup
            pickingUp = false;
            Step current = steps.peek();
            steps.clear();
            steps.add(current);                  // loop() removes the finished step
            if (step.flowerArmDown) steps.add(MatchRoute.raiseArm());
        }
        return true;
    }

    private boolean shoot(boolean first) {
        if (first) { feeding = false; forced = false; faceHeading = Double.NaN; }
        if (driveOnly) { shotDone(); return true; }
        if (!feeding) {
            helpTurretReach();
            gateWanted = true;                   // the gates open once the flywheels are at speed; the intake feeds only after that
            double waited = stepClock.seconds();
            if (!forced && waited >= AutoConfig.FORCE_SHOT_SECONDS) {
                forced = true;
                forcedWhy = robot.notReadyReason();
            }
            boolean ready = robot.readyToFeed() && waited >= AutoConfig.CHASSIS_AIM_SETTLE_SECONDS;
            boolean overdue = forced && waited >= AutoConfig.FORCE_SHOT_SECONDS + GateConfig.OPEN_SECONDS;
            boolean tooLate = clock.seconds() >= AutoConfig.LAST_SHOT_START_SECONDS;
            if (ready || overdue) {
                feeding = true;
                feedPaused = false;
                fedSeconds = 0;
                lastFeedMs = robot.nowMs();
                feedClock.reset();
            } else if (!forced &&
                    (farStart
                            ? waited >= AutoConfig.SHOT_WAIT_SECONDS || tooLate
                            : shots > 0 && tooLate)) {

                gateWanted = false;
                cantShoot = true;
                return true;
            }
            return false;
        }
        double now = robot.nowMs();
        if (!feedPaused) fedSeconds += (now - lastFeedMs) / 1000.0;   // pauses don't count
        lastFeedMs = now;
        if (fedSeconds >= AutoConfig.FEED_SECONDS
                || feedClock.seconds() >= AutoConfig.MAX_VOLLEY_SECONDS) {   // all shot: gates close before the robot moves again
            feeding = false;
            shotDone();
            return true;
        }
        // NEAR start: each ball slows the flywheels, so hold the next one until they recover (as in VKTelOp).
        if (!farStart && !forced) {
            double slowest = Math.min(robot.launcher.rpm1(), robot.launcher.rpm2());
            if (!feedPaused && slowest < robot.targetRpm() - ShotConfig.FEED_PAUSE_DROP_RPM) {
                feedPaused = true;
                pausedAtMs = now;
            } else if (feedPaused && (slowest >= robot.targetRpm() - ShotConfig.FEED_RESUME_RPM
                    || now - pausedAtMs >= AutoConfig.MAX_FEED_PAUSE_SECONDS * 1000.0)) {
                feedPaused = false;
            }
        }
        gateWanted = true;
        if (!feedPaused) {
            intake = AutoConfig.INTAKE_POWER;
            transferRpm = ShotConfig.TRANSFER_RPM;
        }
        return false;
    }

    private void shotDone() {
        loaded = false;
        shots++;
        if (hive.farUp() != aimFar) return;      // the camera already saw it tip while we were feeding
        hive.shotLoad(4, robot.nowMs());
        if (hive.farUp() != aimFar) tips++;
    }

    /**
     * The TURRET aims. The chassis only turns when the cell is out of the turret's reach, or when there is no
     * turret in the configuration. Checked again after each turn, because the robot may still be settling.
     */
    private void helpTurretReach() {
        boolean turning = !Double.isNaN(faceHeading) && !pathDrive.turnTo(faceHeading);
        if (turning) return;
        double turn = !turret.present() ? robot.aimErrorDegrees() : placedFacingCell() ? 0.0 : turret.chassisTurnNeeded();
        if (Math.abs(turn) > FACE_CELL_ABOVE_DEG) faceHeading = MovePaths.redFrame(blue, robot.follower.pose())[2] + turn;
    }

    /** The first shot from the NEAR start: the robot is placed facing the cell, so the turret stays straight ahead. */
    private boolean placedFacingCell() {
        return !farStart && shots == 0 && !aimFar && robot.follower.pose().distance(MovePaths.pose(blue, startSpot)) < 4.0;
    }

    /** Every loop: keep the turret on the cell, also while driving, so it is already there when the robot arrives. */
    private void aimTurret() {
        if (!turret.present()) return;
        boolean straight = placedFacingCell() || parking || finished || clock.seconds() >= 29.3;
        turret.update(robot.nowMs(), robot.follower.pose(), aimFar, straight);
        robot.useTurretAim(turret.onTarget(straight)
                && (!placedFacingCell() || Math.abs(robot.aimErrorDegrees()) <= ShotConfig.CHASSIS_AIM_TOLERANCE_DEGREES));
    }

    // =================================================== THE END ===================================================
    private void finish() {
        finished = true;
        savePose();
        robot.flowerArm.setDown(false);
        robot.follower.stop();
        doing = "done";
    }

    /** For the TeleOp: where we are and which cell is up. */
    private void savePose() {
        Pose p = robot.follower.pose();
        MatchState.save(blue, p.x(), p.y(), p.heading(), hive.farUp(), tips);
    }

    private void report() {
        if (slowClock.seconds() < 0.2) return;
        slowClock.reset();
        Pose p = robot.follower.pose();
        robot.faults.show(telemetry);
        telemetry.addData("Doing", doing);
        if (forcedWhy != null) telemetry.addData("Shot was FORCED because", forcedWhy);
        telemetry.addData("Hive", hive.summary());
        telemetry.addData("Time", "%.1f s   volleys %d   tips %d   re-plans %d", clock.seconds(), shots, tips, replans);
        telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Drive target", pathDrive.targetLabel());
        telemetry.addData("Shot range / target RPM", "%.1f in / %.0f RPM (actual %.0f / %.0f)",
                robot.shotDistance(), robot.targetRpm(), robot.launcher.rpm1(), robot.launcher.rpm2());
        telemetry.addData("Turret", turret.present() ? turret.summary() : "not found: chassis aiming");
        telemetry.addData("Cells", hive.heights(turret.webcam()));
        PanelsRobotView.publishMatch(blue ? "Blue" : "Red", p, hive.farUp());
    }

    @Override
    public void stop() {
        if (robot == null) return;
        if (started && !finished) savePose();
        robot.shutdown();
        if (turret != null) turret.close();
    }
}
