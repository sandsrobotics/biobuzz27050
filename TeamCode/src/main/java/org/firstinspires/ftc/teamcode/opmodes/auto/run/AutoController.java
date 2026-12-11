package org.firstinspires.ftc.teamcode.opmodes.auto.run;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.BioBuzzRoute;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.Route;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.TimeGuard;
import org.firstinspires.ftc.teamcode.pedro.Constants;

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
    private static final double PINPOINT_POLL_SECONDS = 0.25;

    private final HardwareMap hardwareMap;
    private final Alliance alliance;
    private final Route route = BioBuzzRoute.build();
    private final PathBuilder pathBuilder;
    private final PinpointHealth pinpoint;
    private final AutoMechanisms mechanisms;
    private final AutoDashboard dashboard;
    private final DcMotor[] driveMotors;
    private final ElapsedTime pinpointPoll = new ElapsedTime();

    private Follower follower;
    private RouteRunner runner;
    private boolean driveZeroed;
    private String initFault;

    public AutoController(HardwareMap hardwareMap, Telemetry telemetry, Alliance alliance) {
        this.hardwareMap = hardwareMap;
        this.alliance = alliance;
        this.pathBuilder = new PathBuilder(alliance);

        pinpoint = new PinpointHealth(hardwareMap);
        if (pinpoint.available()) {
            try {
                follower = Constants.createForAuto(hardwareMap);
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
        mechanisms = new AutoMechanisms(hardwareMap);
        String plan = new TimeGuard(RobotConfig.AUTO_TOTAL_TIMEOUT_SECONDS).summarize(route);
        dashboard = new AutoDashboard(telemetry, alliance, route, pinpoint, mechanisms, plan, pathBuilder);
        dashboard.update(follower, null);
    }

    /** While waiting for START: keep the Pinpoint status fresh and show the placement telemetry. */
    public void initLoop() {
        if (pinpointPoll.seconds() >= PINPOINT_POLL_SECONDS) {
            pinpoint.refresh();
            pinpointPoll.reset();
        }
        dashboard.update(follower, null);
    }

    public void start() {
        mechanisms.stop();
        String fault = initFault != null ? initFault : chooseLocalizer();

        if (follower != null) {
            follower.setPose(startPose());
            follower.update();
        }
        runner = new RouteRunner(follower, alliance, route);
        if (fault != null) {
            runner.abort("PINPOINT NOT READY: " + fault + ". Power-cycle the robot and re-init.");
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

    /** Confirms the Pinpoint is healthy at START. Returns null when OK, or a fault description. */
    private String chooseLocalizer() {
        pinpoint.refresh();
        return pinpoint.fault();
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
