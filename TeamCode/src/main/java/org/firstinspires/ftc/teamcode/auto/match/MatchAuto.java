package org.firstinspires.ftc.teamcode.auto.match;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.auto.match.MatchRoute.Step;
import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.GateConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PanelsRobotView;
import org.firstinspires.ftc.teamcode.robot.MatchState;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveCamera;

import java.util.ArrayList;
import java.util.List;

/**
 * THE MATCH AUTO: plays the route in MatchRoute one step at a time (drive, dwell, shoot).
 *  - the flywheels spin from START and follow the shot table,
 *  - the turret is aimed from odometry while driving, so it is already there on arrival,
 *  - the next move starts a few inches before the last one ends (blend), and feeding starts a few inches
 *    before the robot stops, but only when the flywheels are at speed AND the turret is aimed,
 *  - LEAVE + PARK are protected: when time runs short it stops what it is doing and parks.
 * It never looks for loose balls: only the preloads, the GARDEN and the FLOWERS.
 */
public abstract class MatchAuto extends OpMode {
    protected abstract boolean blue();

    private final List<Step> route = new ArrayList<>();
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime stepClock = new ElapsedTime();
    private final ElapsedTime feedClock = new ElapsedTime();
    private final ElapsedTime slowClock = new ElapsedTime();

    private Robot robot;
    private int index;
    private boolean stepStarted, feeding, parking, finished, started, extrasAdded;
    private boolean farUp;                  // our estimate of which cell is up right now
    private int shots;                      // volleys fired so far
    private int tips;                       // tips we ESTIMATE happened
    private boolean watchAdded;
    private HiveCamera.Up lastUp = HiveCamera.Up.UNKNOWN;
    private boolean aimFar;
    private double intake;
    private boolean spin;
    private boolean gateWanted, gateForce;       // set by shoot() every loop it runs; anything else = gates closed
    private String doing = "waiting for START";

    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(200);
        Pose start = MovePaths.pose(blue(), FieldConfig.START);
        robot = new Robot(hardwareMap, blue(), Constants.createWithCaps(hardwareMap,
                AutoConfig.MAX_VELOCITY, AutoConfig.MAX_ACCELERATION, AutoConfig.MAX_DECELERATION));
        robot.follower.setPose(start);
        robot.follower.update();
        robot.pinpoint.refresh();
        robot.aimAt(false);
    }

    @Override
    public void init_loop() {
        robot.update();
        robot.camera.learnUpCell();                       // the near cell is up while we wait: learn its tag height
        if (slowClock.seconds() > 0.25) {         // I2C status read: a few times a second only
            slowClock.reset();
            robot.pinpoint.refresh();
            telemetry.addData("Place robot", "%s start, back against the audience wall, intake facing the field",
                    blue() ? "BLUE" : "RED");
            telemetry.addData("Pinpoint", robot.pinpoint.summary());
            telemetry.addData("Turret", robot.turret.available() ? "found (must be centred)" : "servo NOT FOUND");
            telemetry.addData("Camera", robot.camera.status());
            telemetry.addData("Auto will start", robot.pinpoint.ready() ? "YES" : "NO - fix the Pinpoint first");
            robot.faults.show(telemetry);
        }
    }

    @Override
    public void start() {
        robot.pinpoint.refresh();
        if (!robot.pinpoint.ready()) {          // never run blind
            doing = "BLOCKED: Pinpoint " + robot.pinpoint.fault();
            finished = true;
            return;
        }
        started = true;
        robot.follower.setPose(MovePaths.pose(blue(), FieldConfig.START));
        clock.reset();
        farUp = false;
        route.clear();
        route.addAll(MatchRoute.baseRoute());
        index = 0;
        stepStarted = false;
        spin = true;                               // flywheels start spinning now; the gates stay CLOSED until they are ready
        robot.shootGate(false, false);
    }

    // ---------------------------------------------------------------------------------------
    @Override
    public void loop() {
        robot.update();
        if (!started || finished) {
            robot.shootGate(false, false);
            robot.drive(false, 0, 0);
            report();
            return;
        }
        double t = clock.seconds();
        if (t >= AutoConfig.STOP_AT_SECONDS) {
            finish();
            return;
        }
        if (!parking && t > AutoConfig.STOP_AT_SECONDS - parkSeconds()) beginPark();

        gateWanted = false;
        gateForce = false;
        if (index < route.size()) {
            Step step = route.get(index);
            boolean first = !stepStarted;
            if (first) { stepClock.reset(); stepStarted = true; }
            if (run(step, first)) { index++; stepStarted = false; }
        } else if (!watchAdded && !parking && robot.camera.present()) {
            // Let the HIVE finish swinging, so the camera can say which cell is up.
            watchAdded = true;
            route.add(Step.dwell("watching the HIVE", AutoConfig.TIP_WATCH_SECONDS, 0, aimFar));
        } else if (!extrasAdded && !parking) {
            extrasAdded = true;
            planExtras();
        } else if (!parking) {
            beginPark();
        } else {
            finish();
            return;
        }
        robot.aimAt(aimFar);
        robot.shootGate(gateWanted, gateForce);
        robot.drive(spin, intake, 0);
        report();
    }

    private boolean run(Step step, boolean first) {
        aimFar = step.farCell;
        switch (step.kind) {
            case DRIVE: return drive(step, first);
            case DWELL:
                intake = step.intake;
                doing = step.label;
                if (step.label.startsWith("watching")) {
                    HiveCamera.Up u = robot.camera.upCell();
                    if (u != HiveCamera.Up.UNKNOWN) lastUp = u;
                }
                return stepClock.seconds() >= step.seconds;
            default: return shoot(step, first);
        }
    }

    private Step next() { return index + 1 < route.size() ? route.get(index + 1) : null; }

    private boolean drive(Step step, boolean first) {
        if (first) {
            doing = step.label;
            robot.follower.follow(MovePaths.build(step.move, blue()));
        }
        intake = step.intake;
        if (stepClock.seconds() < 0.1) return false;
        Step next = next();
        double tolerance = AutoConfig.ARRIVE_TOLERANCE_IN;
        if (next != null && next.kind == Step.Kind.DRIVE) tolerance = Math.max(tolerance, step.blendIn);
        if (next != null && next.kind == Step.Kind.SHOOT) tolerance = Math.max(tolerance, AutoConfig.EARLY_FEED_RADIUS_IN);
        boolean arrived = !robot.follower.following()
                || robot.follower.distanceToEndpoint() <= tolerance
                || (robot.follower.atParametricEnd() && robot.follower.distanceToEndpoint() < AutoConfig.ARRIVE_TOLERANCE_IN);
        // Timeout: a wall or a ball stopped us a little short. Carry on rather than freeze.
        boolean timedOut = stepClock.seconds() > AutoConfig.DRIVE_TIMEOUT_SECONDS;
        if (timedOut && !arrived) {
            robot.faults.note(String.format(java.util.Locale.US, "Drive '%s' gave up after %.1f s, %.0f in short of its end: blocked or too slow (raise AutoConfig.DRIVE_TIMEOUT_SECONDS or the speed caps)",
                    step.label, stepClock.seconds(), robot.follower.distanceToEndpoint()));
        }
        return arrived || timedOut;
    }

    private boolean shoot(Step step, boolean first) {
        if (first) {
            doing = "shooting " + step.label;
            intake = 0;
            feeding = false;
        }
        gateWanted = true;                         // open the gates once the flywheels are at speed (intake feeds only after that)
        gateForce = stepClock.seconds() >= ShotConfig.MAX_SPINUP_WAIT_SECONDS;
        if (!feeding) {
            boolean ready = robot.readyToFeed() && stepClock.seconds() >= AutoConfig.TURRET_SETTLE_SECONDS;
            if (ready || stepClock.seconds() >= ShotConfig.MAX_SPINUP_WAIT_SECONDS + GateConfig.OPEN_SECONDS) {
                if (!ready) {
                    robot.faults.note(String.format(java.util.Locale.US, "Shot '%s' fed after %.1f s without being ready: %s",
                            step.label, stepClock.seconds(), robot.notReadyReason()));
                }
                feeding = true;
                feedClock.reset();
            }
            return false;
        }
        intake = AutoConfig.FEED_POWER;
        if (feedClock.seconds() < AutoConfig.FEED_SECONDS) return false;
        intake = 0;
        gateWanted = false;                        // all 4 shot: gates close before the robot moves again
        shots++;
        // The route's intent: volley 1 tips the audience cell, volley 3 (garden + flower) tips the far cell,
        // any later volley tips again. Every tip swaps the cell that is up. The camera may correct this guess.
        if (shots == 1 || shots >= 3) { tips++; farUp = (tips % 2) == 1; }
        return true;
    }

    /** After the two rear volleys: look at the HIVE, then add whatever still fits in the clock. */
    private void planExtras() {
        HiveCamera.Up up = lastUp;
        // The camera is only trusted when it clearly says the rear cell is STILL up (we missed).
        boolean rearStillUp = up == HiveCamera.Up.FAR;
        if (up != HiveCamera.Up.UNKNOWN) farUp = rearStillUp;
        double left = AutoConfig.STOP_AT_SECONDS - clock.seconds();
        if (AutoConfig.PARTNER_SWEEP && left > AutoConfig.MIN_TIME_FOR_EXTRA_STEP) {
            route.addAll(MatchRoute.partnerRoute(farUp));   // one extra per auto: no room for both
        } else if ((rearStillUp || AutoConfig.SIDE_FLOWER_AFTER) && left > AutoConfig.MIN_TIME_FOR_EXTRA_STEP) {
            route.addAll(MatchRoute.sideRoute(farUp));
        }
    }

    // ---------------------------------------------------------------------------------------
    private double[] redFrame(Pose p) {
        return new double[] {FieldConfig.rotX(blue(), p.x()), FieldConfig.rotY(blue(), p.y()),
                FieldConfig.rotHeading(blue(), Math.toDegrees(p.heading()))};
    }

    private double parkSeconds() {
        double[] r = redFrame(robot.follower.pose());
        double d = Math.hypot(r[0] - FieldConfig.PARK[0], r[1] - FieldConfig.PARK[1]);
        return d / (AutoConfig.MAX_VELOCITY * 0.7) + AutoConfig.PARK_MARGIN_SECONDS;
    }

    private void beginPark() {
        parking = true;
        spin = false;
        intake = 0;
        route.clear();
        route.add(Step.drive(MatchRoute.park(redFrame(robot.follower.pose())), 0, aimFar, 0));
        index = 0;
        stepStarted = false;
    }

    private void finish() {
        finished = true;
        Pose p = robot.follower.pose();
        MatchState.save(blue(), p.x(), p.y(), p.heading(), farUp, tips);
        robot.shootGate(false, false);
        robot.drive(false, 0, 0);
        robot.follower.stop();
        doing = "done";
    }

    private void report() {
        if (slowClock.seconds() < 0.2) return;
        slowClock.reset();
        Pose p = robot.follower.pose();
        robot.faults.show(telemetry);
        telemetry.addData("Doing", doing);
        telemetry.addData("Time", "%.1f s   volleys %d   tips (estimated) %d", clock.seconds(), shots, tips);
        telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Shot range / target RPM", "%.1f in / %.0f RPM (actual %.0f / %.0f)",
                robot.shotDistance(), robot.targetRpm(), robot.launcher.rpm1(), robot.launcher.rpm2());
        telemetry.addData("Turret", "%.0f deg at %s cell, camera bias %.1f deg, %s",
                robot.turret.angle(), aimFar ? "far" : "near", robot.camera.corrector.bias(),
                robot.aimed() ? "AIMED" : "turning");
        PanelsRobotView.publishMatch(blue() ? "Blue" : "Red", p, farUp);
    }

    @Override
    public void stop() {
        if (robot != null) {
            if (started && !finished) {
                Pose p = robot.follower.pose();
                MatchState.save(blue(), p.x(), p.y(), p.heading(), farUp, tips);
            }
            robot.shutdown();
        }
    }
}
