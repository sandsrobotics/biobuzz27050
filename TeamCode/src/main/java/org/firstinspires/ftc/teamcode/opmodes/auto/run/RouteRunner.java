package org.firstinspires.ftc.teamcode.opmodes.auto.run;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.Block;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.ParkPlanner;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.Route;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.Step;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.TimeGuard;

import java.util.Locale;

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

    RouteRunner(Follower follower, Alliance alliance, Route route) {
        this.follower = follower;
        this.alliance = alliance;
        this.route = route;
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
        if (autoTimer.seconds() >= RobotConfig.AUTO_TOTAL_TIMEOUT_SECONDS) {
            abort("AUTO TIME LIMIT reached");
            return;
        }
        if (active == null) {
            startNextStep(pose);
            return;
        }
        if (!parking && bailoutDue() && guard.mustBailOut(autoTimer.seconds(),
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
        if (stepIndex == 0 && blockIndex > 0 && !guard.blockFits(autoTimer.seconds(), block)) {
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
        if (stepTimer.seconds() >= RobotConfig.AUTO_PATH_TIMEOUT_SECONDS) {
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
