package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute.Step;
import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PanelsRobotView;
import org.firstinspires.ftc.teamcode.robot.MatchState;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveCamera;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * THE MATCH AUTO: plays the route in MatchRoute one step at a time (turn, drive, dwell, shoot).
 *  - the flywheels spin from START and follow the shot table,
 *  - the chassis follows the route headings, so the robot's front faces each HIVE cell,
 *  - the next move starts a few inches before the last one ends (blend), and feeding starts a few inches
 *    before the robot stops, but only when the flywheels are at speed AND the chassis is aimed,
 *  - it completes each route step before moving on, then parks.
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
    private ManualPathDrive manualDrive;
    private int index;
    private boolean stepStarted, feeding, parking, finished, started, extrasAdded;
    private boolean farUp;                  // our estimate of which cell is up right now
    private int shots;                      // volleys fired so far
    private int tips;                       // tips we ESTIMATE happened
    private boolean watchAdded;
    private HiveCamera.Up lastUp = HiveCamera.Up.UNKNOWN;
    private boolean aimFar;
    private double intake;
    private double transferRpm;
    private boolean spin;
    private boolean gateWanted;                  // set by shoot() every loop it runs; anything else = gates closed
    private String doing = "waiting for START";

    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(200);
        Pose start = MovePaths.pose(blue(), FieldConfig.START);
        robot = new Robot(hardwareMap, blue(), Constants.createWithCaps(hardwareMap,
                AutoConfig.MAX_VELOCITY, AutoConfig.MAX_ACCELERATION, AutoConfig.MAX_DECELERATION), false);
        manualDrive = new ManualPathDrive(robot.follower, blue());
        robot.follower.setPose(start);
        robot.follower.update();
        robot.aimAt(false);
    }

    @Override
    public void init_loop() {
        robot.update();
        if (slowClock.seconds() > 0.25) {         // I2C status read: a few times a second only
            slowClock.reset();
            telemetry.addData("Place robot", "%s start x=%.1f y=%.1f heading=%.0f; shoots near HIVE, then turns left 90",
                    blue() ? "BLUE" : "RED", FieldConfig.rotX(blue(), FieldConfig.START[0]),
                    FieldConfig.rotY(blue(), FieldConfig.START[1]),
                    FieldConfig.rotHeading(blue(), FieldConfig.START[2]));
            telemetry.addData("Pinpoint", robot.pinpoint.summary());
            telemetry.addData("Flower arm", robot.flowerArm.position());
            telemetry.addData("Aim error", "%.1f deg", robot.aimErrorDegrees());
            telemetry.addData("Auto will start", robot.pinpoint.ready() ? "YES" : "NO - fix the Pinpoint first");
            robot.faults.show(telemetry);
        }
    }

    @Override
    public void start() {
        if (!robot.pinpoint.ready()) {          // the device identity or sensor status is unusable
            doing = "BLOCKED: Pinpoint " + robot.pinpoint.fault();
            finished = true;
            return;
        }
        started = true;
        robot.follower.setPose(MovePaths.pose(blue(), FieldConfig.START));
        robot.follower.update(); // sync the localizer pose before the first follower path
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
        gateWanted = false;
        transferRpm = 0.0;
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
        robot.shootGate(gateWanted, false);
        robot.drive(spin, intake, transferRpm);
        report();
    }

    private boolean run(Step step, boolean first) {
        aimFar = step.farCell;
        robot.flowerArm.setDown(step.flowerArmDown);
        switch (step.kind) {
            case DRIVE: return drive(step, first);
            case TURN: return turn(step, first);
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

    private boolean turn(Step step, boolean first) {
        if (first) {
            doing = step.label;
        }
        intake = 0;
        return manualDrive.turnTo(step.headingDegrees);
    }

    private Step next() { return index + 1 < route.size() ? route.get(index + 1) : null; }

    private boolean drive(Step step, boolean first) {
        if (first) {
            doing = step.label;
            manualDrive.begin(step.move);
        }
        intake = step.intake;
        return manualDrive.updateMove();
    }

    private boolean shoot(Step step, boolean first) {
        if (first) {
            doing = "shooting " + step.label;
            intake = 0;
            transferRpm = 0.0;
            feeding = false;
        }
        gateWanted = true;                         // open the gates once the flywheels are at speed (intake feeds only after that)
        if (!feeding) {
            boolean ready = robot.readyToFeed() && stepClock.seconds() >= AutoConfig.CHASSIS_AIM_SETTLE_SECONDS;
            if (ready) {
                feeding = true;
                feedClock.reset();
            }
            return false;
        }
        intake = AutoConfig.INTAKE_POWER;
        transferRpm = ShotConfig.TRANSFER_RPM;
        if (feedClock.seconds() < AutoConfig.FEED_SECONDS) return false;
        transferRpm = 0.0;
        gateWanted = false;                        // all 4 shot: gates close before the robot moves again
        intake = 0.0;
        shots++;
        // The route's intent: volley 1 tips the audience cell, volley 3 (garden + flower) tips the far cell,
        // any later volley tips again. Every tip swaps the cell that is up. The camera may correct this guess.
        if (shots == 1 || shots >= 3) { tips++; farUp = (tips % 2) == 1; }
        return true;
    }

    /** After the two rear volleys: look at the HIVE, then add any enabled extra route. */
    private void planExtras() {
        HiveCamera.Up up = lastUp;
        // The camera is only trusted when it clearly says the rear cell is STILL up (we missed).
        boolean rearStillUp = up == HiveCamera.Up.FAR;
        if (up != HiveCamera.Up.UNKNOWN) farUp = rearStillUp;
        if (AutoConfig.PARTNER_SWEEP) {
            route.addAll(MatchRoute.partnerRoute(farUp));   // one extra per auto: no room for both
        } else if (AutoConfig.SIDE_FLOWER_AFTER) {
            route.addAll(MatchRoute.sideRoute(farUp));
        }
    }

    // ---------------------------------------------------------------------------------------
    private double[] redFrame(Pose p) {
        return new double[] {FieldConfig.rotX(blue(), p.x()), FieldConfig.rotY(blue(), p.y()),
                FieldConfig.rotHeading(blue(), Math.toDegrees(p.heading()))};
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
        robot.flowerArm.setDown(false);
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
        telemetry.addData("Drive target", manualDrive.targetLabel());
        telemetry.addData("Drive F/S/T", "%.2f / %.2f / %.2f", manualDrive.forwardCommand(),
                manualDrive.strafeCommand(), manualDrive.turnCommand());
        Map<String, Object> wheels = robot.follower.drivetrain.debug();
        telemetry.addData("Wheel FL/FR", "%s / %s", wheels.get("leftFrontWheelPower"), wheels.get("rightFrontWheelPower"));
        telemetry.addData("Wheel BL/BR", "%s / %s", wheels.get("leftBackWheelPower"), wheels.get("rightBackWheelPower"));
        telemetry.addData("Shot range / target RPM", "%.1f in / %.0f RPM (actual %.0f / %.0f)",
                robot.shotDistance(), robot.targetRpm(), robot.launcher.rpm1(), robot.launcher.rpm2());
        telemetry.addData("Chassis aim", "%.1f deg error at %s cell, %s",
                robot.aimErrorDegrees(), aimFar ? "far" : "near", robot.aimed() ? "AIMED" : "turning");
        telemetry.addData("Flower arm", robot.flowerArm.position());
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
