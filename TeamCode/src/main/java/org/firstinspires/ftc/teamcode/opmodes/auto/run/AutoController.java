package org.firstinspires.ftc.teamcode.opmodes.auto.run;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.RouteModel.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.BioBuzzRoute;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.RouteModel.Block;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.RouteModel.Leg;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.RouteModel.Mech;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.RoutePlanning.ParkPlanner;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.RouteModel.Route;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.RouteModel.Step;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.RoutePlanning.TimeGuard;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PanelsRobotView;
import org.firstinspires.ftc.teamcode.pedro.TestRobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.AuxiliaryMotors;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSpeed;

// STATUS DISPLAY
/**
 * Wires the autonomous together and runs it. The OpMode just forwards its four lifecycle calls here.
 *
 * Loop order, every pass (keep it this way; it is what keeps the robot smooth):
 * <ol>
 *   <li>{@code follower.update()}: localize and drive the current path</li>
 *   <li>{@code runner.update()}: advance the route (start / finish steps, time guard)</li>
 *   <li>{@code mechanisms.apply()}: launcher / intake for the current step</li>
 *   <li>{@code dashboard.update()}: telemetry, throttled to a few times a second</li>
 * </ol>
 * Nothing else may run in the loop. In particular, no I2C reads and no per-pass telemetry.
 */
public final class AutoController {
    private static final String LOG_TAG = "BioBuzzAuto";

    private final HardwareMap hardwareMap;
    private final Alliance alliance;
    private final Route route;
    private final boolean driveOnlyFullRoutePreview;
    private final boolean fullRouteNoTimeLimit;
    private final PathBuilder pathBuilder;
    private final PinpointHealth pinpoint;
    private final AutoMechanisms mechanisms;
    private final AutoDashboard dashboard;
    private final DcMotor[] driveMotors;

    private Follower follower;
    private RouteRunner runner;
    private boolean driveZeroed;
    private String initFault;

    public AutoController(HardwareMap hardwareMap, Telemetry telemetry, Alliance alliance) {
        this(hardwareMap, telemetry, alliance, true);
    }

    /** Runs the same BioBuzz route while leaving launcher and intake motors unmapped and unused. */
    public AutoController(HardwareMap hardwareMap, Telemetry telemetry, Alliance alliance,
                          boolean useMechanisms) {
        this(hardwareMap, telemetry, alliance, useMechanisms, false);
    }

    public AutoController(HardwareMap hardwareMap, Telemetry telemetry, Alliance alliance,
                          boolean useMechanisms, boolean useTestRobotConstants) {
        this(hardwareMap, telemetry, alliance, useMechanisms, useTestRobotConstants, false);
    }

    public AutoController(HardwareMap hardwareMap, Telemetry telemetry, Alliance alliance,
                          boolean useMechanisms, boolean useTestRobotConstants,
                          boolean driveOnlyFullRoutePreview) {
        this(hardwareMap, telemetry, alliance, useMechanisms, useTestRobotConstants,
                driveOnlyFullRoutePreview, driveOnlyFullRoutePreview);
    }

    public AutoController(HardwareMap hardwareMap, Telemetry telemetry, Alliance alliance,
                          boolean useMechanisms, boolean useTestRobotConstants,
                          boolean driveOnlyFullRoutePreview, boolean fullRouteNoTimeLimit) {
        this.hardwareMap = hardwareMap;
        this.alliance = alliance;
        this.driveOnlyFullRoutePreview = driveOnlyFullRoutePreview;
        this.fullRouteNoTimeLimit = fullRouteNoTimeLimit;
        route = driveOnlyFullRoutePreview
                ? BioBuzzRoute.buildDriveOnlyPreview() : BioBuzzRoute.build();
        this.pathBuilder = new PathBuilder(alliance);

        String pinpointName = useTestRobotConstants
                ? TestRobotConstants.PINPOINT_NAME : RobotConfig.PINPOINT;
        pinpoint = new PinpointHealth(hardwareMap, pinpointName);
        if (pinpoint.available()) {
            try {
                follower = useTestRobotConstants
                        ? TestRobotConstants.create(hardwareMap)
                        : Constants.createForAuto(hardwareMap);
            } catch (RuntimeException exception) {
                initFault = "Pinpoint initialization failed: " + exception.getMessage();
            }
        } else {
            initFault = pinpoint.fault();
        }
        if (follower != null) {
            try {
                follower.setPose(startPose());
                follower.update();
            } catch (RuntimeException exception) {
                initFault = "Pinpoint update failed: " + exception.getMessage();
                follower.stop();
                follower = null;
            }
        }
        pinpoint.refresh();

        driveMotors = new DcMotor[] {
                hardwareMap.get(DcMotor.class, RobotConfig.FRONT_LEFT_MOTOR),
                hardwareMap.get(DcMotor.class, RobotConfig.FRONT_RIGHT_MOTOR),
                hardwareMap.get(DcMotor.class, RobotConfig.BACK_LEFT_MOTOR),
                hardwareMap.get(DcMotor.class, RobotConfig.BACK_RIGHT_MOTOR)
        };
        mechanisms = new AutoMechanisms(hardwareMap, useMechanisms);
        dashboard = new AutoDashboard(telemetry, alliance, route, pinpoint, pathBuilder,
                fullRouteNoTimeLimit);
        dashboard.update(follower, null);
    }

    /** While waiting for START: keep the Pinpoint status fresh and show the placement telemetry. */
    public void initLoop() {
        dashboard.update(follower, null);
    }

    public void start() {
        mechanisms.stop();
        String fault = initFault;

        if (follower != null) {
            follower.setPose(startPose());
            follower.update();
        }
        runner = new RouteRunner(follower, alliance, route, fullRouteNoTimeLimit);
        if (fault != null) {
            runner.abort("PINPOINT " + fault);
        } else {
            runner.start();
        }
    }

    public void loop() {
        if (follower != null) follower.update();
        if (runner != null) {
            runner.update();
            if (follower != null) mechanisms.apply(runner.mechanisms(), follower.pose());
            else mechanisms.stop();
            if (runner.state() == RouteRunner.State.DONE || runner.state() == RouteRunner.State.ABORTED) {
                zeroDriveOnce();
            }
        }
        dashboard.update(follower, runner);
    }

    public void stop() {
        RobotLog.ii(LOG_TAG, "STOP step=%s status=%s", runner == null ? "Init" : runner.stepName(),
                runner == null ? "Ready" : runner.status());
        mechanisms.stop();
        if (follower != null) follower.stop();
        zeroDriveOnce();
    }

    /** Pedro applies stop() on its next update; zero the wheels directly as a backstop (once). */
    private void zeroDriveOnce() {
        if (driveZeroed) return;
        driveZeroed = true;
        for (DcMotor motor : driveMotors) motor.setPower(0.0);
    }

    /** The pose the robot must be placed at, in real field coordinates for this alliance. */
    private Pose startPose() {
        return pathBuilder.pose(route.startX, route.startY, route.startHeadingDeg);
    }
}


/**
 * Driver Station + Panels telemetry for the auto. Telemetry is one of the slowest things in the
 * loop, so it is only built and sent a few times a second (RobotConfig.AUTO_TELEMETRY_PERIOD_SECONDS).
 * It also measures the loop time, so you can see on the Driver Station whether the loop is healthy.
 */
final class AutoDashboard {
    // LAUNCHER AND INTAKE
/** Shown first so you can tell the robot is running THIS code and not an older build. */
    static final String BUILD_ID = "BBAUTO-DRIVE-ONLY-20261218-6";

    private static final double HEALTHY_LOOP_MS = 25.0;

    private final Telemetry telemetry;
    private final Alliance alliance;
    private final Route route;
    private final PinpointHealth pinpoint;
    private final boolean fullRouteNoTimeLimit;
    private final List<Pose> panelsWaypoints = new ArrayList<>();
    private final ElapsedTime sendTimer = new ElapsedTime();

    // Loop-time statistics over the last window.
    private long lastLoopNanos;
    private double windowSumMs;
    private int windowCount;
    private double windowMaxMs;
    private double shownAvgMs;
    private double shownMaxMs;

    AutoDashboard(Telemetry telemetry, Alliance alliance, Route route, PinpointHealth pinpoint,
                  PathBuilder pathBuilder, boolean fullRouteNoTimeLimit) {
        this.telemetry = telemetry;
        this.alliance = alliance;
        this.route = route;
        this.pinpoint = pinpoint;
        this.fullRouteNoTimeLimit = fullRouteNoTimeLimit;
        for (double[] p : route.waypoints()) {
            panelsWaypoints.add(pathBuilder.pose(p[0], p[1], p[2]));
        }
    }

    /** Call EVERY loop pass (cheap). It decides for itself when to send. */
    void update(Follower follower, RouteRunner runner) {
        measureLoop();
        if (sendTimer.seconds() < RobotConfig.AUTO_TELEMETRY_PERIOD_SECONDS) return;
        sendTimer.reset();
        shownAvgMs = windowCount == 0 ? 0.0 : windowSumMs / windowCount;
        shownMaxMs = windowMaxMs;
        windowSumMs = 0.0;
        windowCount = 0;
        windowMaxMs = 0.0;

        Pose pose = follower == null ? null : follower.pose();
        String step = runner == null ? "Waiting for START" : runner.stepName();
        String status = runner == null ? "Ready" : runner.status();
        String loop = String.format(Locale.US, "%.1f ms avg, %.1f ms max (%.0f Hz)%s", shownAvgMs,
                shownMaxMs, shownAvgMs > 0.0 ? 1000.0 / shownAvgMs : 0.0,
                shownAvgMs > HEALTHY_LOOP_MS ? "  <-- SLOW" : "");
        String pose3 = pose == null ? "unavailable (Pinpoint not detected)" : poseText(pose);
        String elapsed = runner == null ? "0.0" : fullRouteNoTimeLimit
                ? String.format(Locale.US, "%.1f / no limit", runner.elapsedSeconds())
                : String.format(Locale.US, "%.1f / %.1f", runner.elapsedSeconds(),
                        RobotConfig.AUTO_TOTAL_TIMEOUT_SECONDS);

        telemetry.addData("BUILD", BUILD_ID);
        telemetry.addData("Step", alliance.displayName() + " / " + step);
        telemetry.addData("Status", status);
        telemetry.addData("Pinpoint", pinpoint.summary());
        telemetry.addData("Pose", pose3);
        telemetry.addData("Loop time", loop);
        if (fullRouteNoTimeLimit) telemetry.addData("Elapsed", elapsed);

        PanelsRobotView.telemetry().addData("BUILD", BUILD_ID);
        PanelsRobotView.telemetry().addData("Step", alliance.displayName() + " / " + step);
        PanelsRobotView.telemetry().addData("Status", status);
        PanelsRobotView.telemetry().addData("Pinpoint", pinpoint.summary());
        PanelsRobotView.telemetry().addData("Pose", pose3);
        PanelsRobotView.telemetry().addData("Loop", loop);
        if (pose != null) PanelsRobotView.publishAuto(alliance.displayName(), pose, panelsWaypoints);
        // Panels pushes its own telemetry and then the Driver Station's.
        PanelsRobotView.telemetry().update(telemetry);
    }

    private void measureLoop() {
        long now = System.nanoTime();
        if (lastLoopNanos != 0L) {
            double ms = (now - lastLoopNanos) / 1.0e6;
            windowSumMs += ms;
            windowCount++;
            windowMaxMs = Math.max(windowMaxMs, ms);
        }
        lastLoopNanos = now;
    }

    private static String poseText(Pose pose) {
        return String.format(Locale.US, "(%.1f, %.1f, %.1f deg)", pose.x(), pose.y(),
                Math.toDegrees(pose.heading()));
    }
}


/**
 * Turns the route's {@link Mech} flags into launcher / intake commands. Call {@link #apply} every
 * loop; the motors are only re-commanded when the value actually changes (see AuxiliaryMotors), and
 * the launcher is only read back while a shot is waiting for the launcher to spin up.
 */
final class AutoMechanisms {
    private final AuxiliaryMotors motors;
    private final ElapsedTime launcherSpin = new ElapsedTime();
    private final ElapsedTime feedWait = new ElapsedTime();
    private final ElapsedTime rpmPoll = new ElapsedTime();
    private boolean wasLaunching;
    private boolean wasFeeding;
    private double rpm1, rpm2;
    private boolean haveRpm;
    private double launcherRpm;
    private double intakePower;
    private String feedState = "off";

    AutoMechanisms(HardwareMap hardwareMap, boolean enabled) {
        motors = enabled ? new AuxiliaryMotors(hardwareMap) : null;
        if (motors != null) motors.stop();
    }

    void apply(int flags, Pose robotPose) {
        if (motors == null) {
            launcherRpm = 0.0;
            intakePower = 0.0;
            feedState = "disabled (chassis-only test)";
            return;
        }
        boolean launching = (flags & Mech.LAUNCH) != 0;
        boolean feeding = launching && (flags & Mech.FEED) != 0;
        if (launching && !wasLaunching) launcherSpin.reset();
        if (feeding && !wasFeeding) {
            feedWait.reset();
            rpmPoll.reset();
            haveRpm = false;
        }
        wasLaunching = launching;
        wasFeeding = feeding;

        launcherRpm = launching ? shotRpm(robotPose) : 0.0;
        intakePower = intakePower(flags, feeding);
        motors.setMechanism(launcherRpm, intakePower);
    }

    void stop() {
        wasLaunching = false;
        wasFeeding = false;
        launcherRpm = 0.0;
        intakePower = 0.0;
        feedState = "off";
        if (motors != null) motors.stop();
    }

    double targetRpm() { return launcherRpm; }

    double intakePower() { return intakePower; }

    // PEDRO PATH CREATION
/** Why the feed is (not) running, for the dashboard. */
    String feedState() { return feedState; }

    /** Launcher encoder RPMs and intake powers as read back from the hardware (costs hub reads). */
    String actualSummary() { return motors == null ? "mechanisms disabled" : motors.speedSummary(); }

    private double intakePower(int flags, boolean feeding) {
        if ((flags & Mech.INTAKE) != 0) {
            feedState = "off";
            return RobotConfig.AUTO_DEFAULT_INTAKE_POWER;
        }
        if (feeding) {
            if (readyToFeed()) return RobotConfig.AUTO_FEED_POWER;
            return 0.0;
        }
        feedState = "off";
        if ((flags & Mech.PLACE) != 0) return RobotConfig.AUTO_PLACEMENT_INTAKE_POWER;
        return 0.0;
    }

    /**
     * Feed once the launcher has had its minimum spin-up AND both motors are near the target speed,
     * or once we have waited AUTO_FEED_MAX_WAIT_SECONDS (a launcher that never reaches speed must
     * not silently block every shot).
     */
    private boolean readyToFeed() {
        if (launcherSpin.seconds() < RobotConfig.AUTO_SHOOTER_SPINUP_SECONDS) {
            feedState = "spinning up";
            return false;
        }
        if (!haveRpm || rpmPoll.seconds() >= RobotConfig.AUTO_LAUNCHER_POLL_SECONDS) {
            rpm1 = Math.abs(motors.launcherRpm1());   // abs: only the speed matters, not the sign
            rpm2 = Math.abs(motors.launcherRpm2());
            rpmPoll.reset();
            haveRpm = true;
        }
        double needed = launcherRpm * RobotConfig.AUTO_LAUNCHER_READY_FRACTION;
        if (rpm1 >= needed && rpm2 >= needed) {
            feedState = "feeding";
            return true;
        }
        if (feedWait.seconds() >= RobotConfig.AUTO_FEED_MAX_WAIT_SECONDS) {
            feedState = "feeding (launcher slow; timed out)";
            return true;
        }
        feedState = String.format(Locale.US, "waiting for RPM %.0f/%.0f of %.0f", rpm1, rpm2, needed);
        return false;
    }

    /** Distance-based shot speed, snapped to a step so it is not re-sent on every tiny pose change. */
    private static double shotRpm(Pose pose) {
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y())) return 0.0;
        double distance = Math.hypot(pose.x() - RobotConfig.FIELD_CENTER_X,
                pose.y() - RobotConfig.FIELD_CENTER_Y);
        double rpm = LauncherSpeed.targetRpmForDistance(distance);
        double step = RobotConfig.AUTO_LAUNCHER_RPM_STEP;
        return step > 0.0 ? Math.round(rpm / step) * step : rpm;
    }
}


/**
 * Turns a list of red-frame {@link Leg}s into ONE Pedro path for the given alliance. Several legs
 * become a single chained path, so the robot flows through the joints instead of stopping.
 * This is the only place the route's numbers are handed to Pedro.
 */
final class PathBuilder {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Alliance alliance;

    PathBuilder(Alliance alliance) {
        this.alliance = alliance;
    }

    // PINPOINT CHECK
/** A pose in real field coordinates from red-frame numbers. */
    Pose pose(double redX, double redY, double redHeadingDeg) {
        return poses.of(alliance.x(redX), alliance.y(redY), alliance.headingDeg(redHeadingDeg));
    }

    /** The path that starts at {@code from} (real field pose) and drives every leg in order. */
    Path build(Pose from, List<Leg> legs) {
        List<Path> segments = new ArrayList<>();
        Pose previous = from;
        for (Leg leg : legs) {
            Pose end = pose(leg.x, leg.y, leg.headingDeg);
            // A "facing" leg holds its own heading from its first inch, so its start pose carries it.
            Pose start = leg.holdHeading
                    ? poses.of(previous.x(), previous.y(), alliance.headingDeg(leg.headingDeg))
                    : previous;
            segments.add(segment(start, end, leg));
            previous = end;
        }
        return segments.size() == 1 ? segments.get(0) : Paths.path(segments.toArray(new Path[0]));
    }

    private Path segment(Pose start, Pose end, Leg leg) {
        if (leg.curved) {
            Pose control = poses.of(alliance.x(leg.controlX), alliance.y(leg.controlY), 0.0);
            return Paths.curve(start, control, end).linear(start, end);
        }
        return Paths.line(start, end).linear(start, end);
    }
}


/**
 * Watches the goBILDA Pinpoint BEFORE the match. {@link #refresh} reads the device (an I2C
 * transaction), so call it a few times a second in init and once at START, never inside the run loop.
 */
final class PinpointHealth {
    private final GoBildaPinpointDriver pinpoint;
    private String fault = "not checked yet";
    private String summary = "not checked yet";

    PinpointHealth(HardwareMap hardwareMap, String hardwareName) {
        // tryGet: a missing Pinpoint is reported as a fault instead of crashing INIT.
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, hardwareName);
        if (pinpoint == null) {
            fault = "'" + hardwareName + "' is not in the robot configuration";
            summary = fault;
        }
    }

    boolean available() { return pinpoint != null; }

    void refresh() {
        if (pinpoint == null) return;
        try {
            pinpoint.update();
            int id = pinpoint.getDeviceID();
            int version = pinpoint.getDeviceVersion();
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            summary = String.format(Locale.US, "id=%d version=%d status=%s", id, version, status);
            // Pinpoint revisions can report different IDs. READY plus a firmware version is the
            // health signal; do not reject a working unit based on a hard-coded ID.
            boolean healthy = version > 0 && status == GoBildaPinpointDriver.DeviceStatus.READY;
            fault = healthy ? null : summary;
        } catch (RuntimeException exception) {
            fault = "read failed: " + exception.getMessage();
            summary = fault;
        }
    }

    boolean ready() { return fault == null; }

    // ROUTE EXECUTION AND PARKING
/** Null when healthy, otherwise a description of what is wrong. */
    String fault() { return fault; }

    String summary() { return ready() ? "READY (" + summary + ")" : "NOT READY (" + summary + ")"; }
}


/**
 * Plays a {@link Route}: starts each step in order, decides when it is finished, and parks when
 * the clock says so. It never touches motors directly; it hands paths to the follower and tells
 * the caller which mechanisms the current step wants ({@link #mechanisms()}).
 *
 * Call {@link #update()} once per loop, right after {@code follower.update()}.
 *
 * Rules worth knowing:
 *  - A step ends the moment the next one can begin, in the SAME update, so mechanism flags never
 *    blink off between steps.
 *  - Before each block the {@link TimeGuard} checks the block plus the park drive fit; if not, the
 *    rest of the route is skipped and the robot parks. If the run falls behind, the same guard
 *    abandons the current step and parks.
 *  - A drive that takes too long (blocked or very slow) is abandoned and the robot parks instead;
 *    only a stuck PARK drive stops the robot where it is.
 *  - Parking always runs last, and its path is chosen from the robot's actual position.
 */
final class RouteRunner {
    enum State { READY, RUNNING, DONE, ABORTED }

    private static final String LOG_TAG = "BioBuzzAuto";

    /** Ignore "path finished" for this long after starting a path (lets the follower register it). */
    private static final double PATH_START_GRACE_SECONDS = 0.15;
    /** A drive may also end when Pedro reports the end of the path AND we are this close to it. */
    private static final double PARAMETRIC_END_RADIUS_INCHES = 4.0;
    /** Fallback: sitting this close to the end for this long counts as arrived. */
    private static final double SETTLED_RADIUS_INCHES = 2.5;
    private static final double SETTLED_SECONDS = 0.35;
    /** How often the bail-out check runs. */
    private static final double BAILOUT_CHECK_SECONDS = 0.1;

    private final Follower follower;
    private final Alliance alliance;
    private final Route route;
    private final PathBuilder pathBuilder;
    private final TimeGuard guard = new TimeGuard(RobotConfig.AUTO_TOTAL_TIMEOUT_SECONDS);
    private final boolean fullRouteNoTimeLimit;

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private final ElapsedTime settledTimer = new ElapsedTime();
    private final ElapsedTime bailoutTimer = new ElapsedTime();

    private State state = State.READY;
    private int blockIndex;
    private int stepIndex;          // next step to start within the current block
    private Step active;            // null only before the first step starts
    private boolean parking;
    private double activeEndX, activeEndY;   // active drive's end point, real field coordinates
    private boolean nearEnd;
    private int mechanisms;
    private String status = "Ready";
    private String skipped = "nothing";

    RouteRunner(Follower follower, Alliance alliance, Route route, boolean fullRouteNoTimeLimit) {
        this.follower = follower;
        this.alliance = alliance;
        this.route = route;
        this.fullRouteNoTimeLimit = fullRouteNoTimeLimit;
        this.pathBuilder = new PathBuilder(alliance);
    }

    // ------------------------------------------------------------------ control

    void start() {
        blockIndex = 0;
        stepIndex = 0;
        active = null;
        parking = false;
        mechanisms = 0;
        autoTimer.reset();
        bailoutTimer.reset();
        state = State.RUNNING;
        RobotLog.ii(LOG_TAG, "START alliance=%s plan=%s", alliance.displayName(), guard.summarize(route));
    }

    void abort(String reason) {
        if (state == State.ABORTED || state == State.DONE) return;
        RobotLog.ee(LOG_TAG, "ABORT step=%s reason=%s pose=%s t=%.1f", stepName(), reason,
                follower == null ? "unavailable" : poseText(follower.pose()), autoTimer.seconds());
        status = reason;
        mechanisms = 0;
        if (follower != null) follower.stop();
        state = State.ABORTED;
    }

    /** Advance the route. Call once per loop after follower.update(). */
    void update() {
        if (state != State.RUNNING) return;

        Pose pose = follower.pose();
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y()) || !Double.isFinite(pose.heading())) {
            abort("LOCALIZER INVALID: pose is not finite");
            return;
        }
        if (!fullRouteNoTimeLimit && autoTimer.seconds() >= RobotConfig.AUTO_TOTAL_TIMEOUT_SECONDS) {
            abort("AUTO TIME LIMIT reached");
            return;
        }
        if (active == null) {
            startNextStep(pose);
            return;
        }
        if (!fullRouteNoTimeLimit && !parking && bailoutDue() && guard.mustBailOut(autoTimer.seconds(),
                alliance.x(pose.x()), alliance.y(pose.y()))) {
            skipped = "bailed out of '" + active.name + "' at " + seconds(autoTimer.seconds());
            RobotLog.ww(LOG_TAG, "BAILOUT %s -> parking", skipped);
            beginPark(pose);
            return;
        }
        if (isFinished(active, pose)) startNextStep(pose);
    }

    // ------------------------------------------------------------------ what the caller can read

    State state() { return state; }

    /** Mechanism flags (see Mech) the active step wants; 0 when idle, finished or aborted. */
    int mechanisms() { return state == State.RUNNING ? mechanisms : 0; }

    String status() { return status; }

    String stepName() {
        if (state == State.ABORTED) return "Stopped with error";
        if (state == State.DONE) return "Complete";
        return active == null ? "Init" : active.name;
    }

    String skipped() { return skipped; }

    double elapsedSeconds() { return autoTimer.seconds(); }

    /** Seconds the current step has been running. */
    double stepSeconds() { return stepTimer.seconds(); }

    // ------------------------------------------------------------------ stepping

    private void startNextStep(Pose pose) {
        if (parking) {            // the park step just finished
            finish();
            return;
        }
        if (blockIndex < route.blocks.size() && stepIndex >= route.blocks.get(blockIndex).steps.size()) {
            blockIndex++;
            stepIndex = 0;
        }
        if (blockIndex >= route.blocks.size()) {
            beginPark(pose);
            return;
        }
        Block block = route.blocks.get(blockIndex);
        // The first block (the preload) always runs; every later block must fit with time to park.
        if (!fullRouteNoTimeLimit && stepIndex == 0 && blockIndex > 0
                && !guard.blockFits(autoTimer.seconds(), block)) {
            skipped = "from '" + block.name + "' at " + seconds(autoTimer.seconds());
            RobotLog.ww(LOG_TAG, "SKIP remaining blocks %s -> parking", skipped);
            beginPark(pose);
            return;
        }
        Step next = block.steps.get(stepIndex++);
        begin(next, next.isDrive() ? plannedStart(next) : null);
    }

    private void beginPark(Pose pose) {
        parking = true;
        Step park = ParkPlanner.plan(alliance.x(pose.x()), alliance.y(pose.y()),
                Math.toDegrees(pose.heading()));
        if (park == null) {
            finish();
            return;
        }
        // Park starts from where the robot really is; it may be anywhere after a bail-out.
        begin(park, pose);
    }

    private void begin(Step step, Pose from) {
        active = step;
        mechanisms = step.mech;
        status = step.name;
        stepTimer.reset();
        settledTimer.reset();
        nearEnd = false;
        RobotLog.ii(LOG_TAG, "STEP %s t=%.1f pose=%s", step.name, autoTimer.seconds(),
                poseText(follower.pose()));
        if (!step.isDrive()) return;

        activeEndX = alliance.x(step.endX);
        activeEndY = alliance.y(step.endY);
        Path path = pathBuilder.build(from, step.legs);
        follower.follow(path);
    }

    private Pose plannedStart(Step step) {
        return pathBuilder.pose(step.startX, step.startY, step.startHeadingDeg);
    }

    private void finish() {
        state = State.DONE;
        status = "Complete";
        mechanisms = 0;
        follower.stop();
        RobotLog.ii(LOG_TAG, "COMPLETE pose=%s elapsed=%.1f", poseText(follower.pose()),
                autoTimer.seconds());
    }

    // ------------------------------------------------------------------ is the step done?

    private boolean isFinished(Step step, Pose pose) {
        if (!step.isDrive()) return stepTimer.seconds() >= step.waitSeconds;

        double distance = Math.hypot(activeEndX - pose.x(), activeEndY - pose.y());
        if (!fullRouteNoTimeLimit && stepTimer.seconds() >= RobotConfig.AUTO_PATH_TIMEOUT_SECONDS) {
            if (distance <= SETTLED_RADIUS_INCHES) {
                RobotLog.ww(LOG_TAG, "%s: path never reported done but robot is %.1f in away; moving on",
                        step.name, distance);
                return true;
            }
            String why = "'" + step.name + "' did not finish (" + seconds(distance) + " in left)";
            if (parking) {
                abort("PATH TIMEOUT: " + why);       // even the park drive is stuck: stop safely
            } else {
                // Slow or blocked: give up on the rest of the route and go park instead of freezing.
                skipped = "timed out: " + why;
                RobotLog.ww(LOG_TAG, "PATH TIMEOUT %s -> parking", why);
                beginPark(pose);
            }
            return false;
        }
        if (stepTimer.seconds() < PATH_START_GRACE_SECONDS) return false;

        // 1. Close enough to hand off to the next step (a pause can start while the path finishes).
        if (step.handoffInches > 0.0 && distance <= step.handoffInches) return true;
        // 2. Pedro says the path is over.
        if (!follower.following()) return true;
        // 3. Pedro says we are at the end of the path (and the robot really is near it).
        if (follower.atParametricEnd() && distance <= PARAMETRIC_END_RADIUS_INCHES) return true;
        // 4. Fallback: the robot has been sitting at the end for a moment.
        boolean close = distance <= Math.max(step.handoffInches, SETTLED_RADIUS_INCHES);
        if (!close) {
            nearEnd = false;
            return false;
        }
        if (!nearEnd) {
            nearEnd = true;
            settledTimer.reset();
        }
        return settledTimer.seconds() >= SETTLED_SECONDS;
    }

    private boolean bailoutDue() {
        if (bailoutTimer.seconds() < BAILOUT_CHECK_SECONDS) return false;
        bailoutTimer.reset();
        return true;
    }

    // ------------------------------------------------------------------ formatting

    private static String seconds(double value) {
        return String.format(Locale.US, "%.1f", value);
    }

    private static String poseText(Pose pose) {
        return String.format(Locale.US, "(%.1f, %.1f, %.1f deg)", pose.x(), pose.y(),
                Math.toDegrees(pose.heading()));
    }
}
