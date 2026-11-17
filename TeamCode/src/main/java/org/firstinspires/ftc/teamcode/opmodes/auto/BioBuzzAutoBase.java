package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PanelsRobotView;
import org.firstinspires.ftc.teamcode.subsystems.AuxiliaryMotors;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/** Fresh, linear BioBuzz route: pickup, HIVE standoff, spin up, and feed. */
public abstract class BioBuzzAutoBase extends OpMode {
    private static final int IDLE = 0;
    private static final int DRIVE_TO_PICKUP = 1;
    private static final int COLLECT = 2;
    private static final int DRIVE_TO_HIVE = 3;
    private static final int SPIN_UP = 4;
    private static final int FEED = 5;
    private static final int COMPLETE = 6;
    private static final int ABORTED = 7;
    private static final String LOG_TAG = "BioBuzzAuto";

    protected final PoseFactory poses = PoseFactory.degrees();
    protected abstract Pose startPose();
    protected abstract Pose pickupPose();
    protected abstract Pose hivePose();
    protected abstract String alliance();

    private Follower follower;
    private AuxiliaryMotors mechanisms;
    private DcMotor[] driveMotors;
    private Command activePath;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime pathTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime logTimer = new ElapsedTime();
    private final PathHeadingWatchdog headingWatchdog = new PathHeadingWatchdog();
    private int stage = IDLE;
    private String status = "Ready";
    private double expectedTurn;

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose());
        follower.update();
        driveMotors = new DcMotor[] {
                hardwareMap.get(DcMotor.class, RobotConfig.FRONT_LEFT_MOTOR),
                hardwareMap.get(DcMotor.class, RobotConfig.FRONT_RIGHT_MOTOR),
                hardwareMap.get(DcMotor.class, RobotConfig.BACK_LEFT_MOTOR),
                hardwareMap.get(DcMotor.class, RobotConfig.BACK_RIGHT_MOTOR)
        };
        mechanisms = new AuxiliaryMotors(hardwareMap);
        mechanisms.stop();
        showStatus(false);
    }

    @Override
    public void init_loop() {
        showStatus(false);
    }

    @Override
    public void start() {
        Scheduler.reset();
        mechanisms.stop();
        follower.setPose(startPose());
        follower.update();
        autoTimer.reset();
        logTimer.reset();
        stage = DRIVE_TO_PICKUP;
        status = "Driving to pickup";
        RobotLog.ii(LOG_TAG, "START alliance=%s start=%s pickup=%s hive=%s",
                alliance(), poseText(startPose()), poseText(pickupPose()), poseText(hivePose()));
        schedulePath(pickupPose());
    }

    @Override
    public void loop() {
        follower.update();
        if (!finitePose(follower.pose())) {
            abort("LOCALIZER INVALID: pose is not finite");
        } else {
            Scheduler.execute();
        }

        boolean pathRunning = activePath != null && Scheduler.isScheduled(activePath);
        if (isDriving() && pathRunning && pathTimer.seconds() >= RobotConfig.AUTO_PATH_TIMEOUT_SECONDS) {
            abort("PATH TIMEOUT: route segment did not finish");
            pathRunning = false;
        } else if (isDriving() && pathRunning && headingWatchdog.update(follower.pose().heading())) {
            abort("TURN LIMIT: heading left the route's expected turn range");
            pathRunning = false;
        }

        if (autoTimer.seconds() >= RobotConfig.AUTO_TOTAL_TIMEOUT_SECONDS
                && stage != COMPLETE && stage != ABORTED) {
            abort("AUTO TIME LIMIT reached");
            pathRunning = false;
        }

        advance(pathRunning);
        applyMotors();
        PanelsRobotView.publish(alliance(), follower.pose());
        showStatus(pathRunning);
    }

    private void schedulePath(Pose target) {
        Pose from = follower.pose();
        headingWatchdog.reset(from.heading(), target.heading(),
                RobotConfig.AUTO_PATH_HEADING_TOLERANCE_DEGREES);
        expectedTurn = headingWatchdog.getExpectedTurnDegrees();
        Path path = line(from, target).linear(from, target);
        activePath = follow(follower, path);
        pathTimer.reset();
        Scheduler.schedule(activePath);
        RobotLog.ii(LOG_TAG, "PATH stage=%s from=%s to=%s expectedTurn=%.1fdeg",
                stageName(), poseText(from), poseText(target), expectedTurn);
    }

    private void advance(boolean pathRunning) {
        if (stage == DRIVE_TO_PICKUP && !pathRunning) {
            activePath = null;
            stage = COLLECT;
            phaseTimer.reset();
            status = "Collecting at pickup";
            RobotLog.ii(LOG_TAG, "STAGE COLLECT pose=%s seconds=%.1f", poseText(follower.pose()),
                    RobotConfig.AUTO_DEFAULT_COLLECTION_SECONDS);
        } else if (stage == COLLECT
                && phaseTimer.seconds() >= RobotConfig.AUTO_DEFAULT_COLLECTION_SECONDS) {
            stage = DRIVE_TO_HIVE;
            status = "Driving to HIVE; launcher pair spinning";
            RobotLog.ii(LOG_TAG, "STAGE DRIVE_TO_HIVE pose=%s", poseText(follower.pose()));
            schedulePath(hivePose());
        } else if (stage == DRIVE_TO_HIVE && !pathRunning) {
            activePath = null;
            stage = SPIN_UP;
            phaseTimer.reset();
            status = "At HIVE; spin-up";
            RobotLog.ii(LOG_TAG, "STAGE SPIN_UP pose=%s", poseText(follower.pose()));
        } else if (stage == SPIN_UP && phaseTimer.seconds() >= RobotConfig.AUTO_SHOOTER_SPINUP_SECONDS) {
            stage = FEED;
            phaseTimer.reset();
            status = "Shooting/feed for 5 seconds";
            RobotLog.ii(LOG_TAG, "STAGE FEED pose=%s duration=%.1f", poseText(follower.pose()),
                    RobotConfig.AUTO_SHOOT_SECONDS);
        } else if (stage == FEED && phaseTimer.seconds() >= RobotConfig.AUTO_SHOOT_SECONDS) {
            stage = COMPLETE;
            status = "Complete";
            mechanisms.stop();
            follower.stop();
            RobotLog.ii(LOG_TAG, "COMPLETE pose=%s elapsed=%.1f", poseText(follower.pose()), autoTimer.seconds());
        }
    }

    private void applyMotors() {
        if (mechanisms == null) return;
        double intake = 0.0;
        double launcher = 0.0;
        if (stage == DRIVE_TO_PICKUP || stage == COLLECT) {
            intake = RobotConfig.AUTO_DEFAULT_INTAKE_POWER;
        } else if (stage == DRIVE_TO_HIVE || stage == SPIN_UP) {
            launcher = shotPower();
        } else if (stage == FEED) {
            launcher = shotPower();
            intake = RobotConfig.AUTO_FEED_POWER;
        }
        mechanisms.setMechanismPowers(launcher, intake);
    }

    private double shotPower() {
        Pose p = follower.pose();
        if (!finitePose(p)) return 0.0;
        double distance = Math.hypot(p.x() - RobotConfig.FIELD_CENTER_X, p.y() - RobotConfig.FIELD_CENTER_Y);
        double span = RobotConfig.TELEOP_SHOT_FAR_DISTANCE_INCHES
                - RobotConfig.TELEOP_SHOT_NEAR_DISTANCE_INCHES;
        double fraction = Math.max(0.0, Math.min(1.0,
                (distance - RobotConfig.TELEOP_SHOT_NEAR_DISTANCE_INCHES) / span));
        double power = RobotConfig.TELEOP_SHOT_NEAR_POWER
                + fraction * (RobotConfig.TELEOP_SHOT_FAR_POWER - RobotConfig.TELEOP_SHOT_NEAR_POWER);
        return Math.min(RobotConfig.TELEOP_SHOT_MAX_POWER, power);
    }

    private boolean isDriving() {
        return stage == DRIVE_TO_PICKUP || stage == DRIVE_TO_HIVE;
    }

    private void abort(String reason) {
        if (stage == ABORTED || stage == COMPLETE) return;
        status = reason;
        RobotLog.ee(LOG_TAG, "ABORT stage=%s reason=%s pose=%s pathSec=%.1f turn=%.1f expected=%.1f",
                stageName(), reason, follower == null ? "unavailable" : poseText(follower.pose()),
                pathTimer.seconds(), headingWatchdog.getUnwrappedTurnDegrees(), expectedTurn);
        Scheduler.reset();
        activePath = null;
        if (follower != null) follower.stop();
        if (mechanisms != null) mechanisms.stop();
        stage = ABORTED;
    }

    private void showStatus(boolean pathRunning) {
        Pose pose = follower == null ? startPose() : follower.pose();
        telemetry.addData("Alliance / auto stage", alliance() + " / " + stageName());
        telemetry.addData("Status", status);
        telemetry.addData("Pose x/y/heading", poseText(pose));
        telemetry.addData("Path active / follower", pathRunning + " / "
                + (follower == null ? "not initialized" : follower.mode()));
        telemetry.addData("Path seconds / timeout", "%.1f / %.1f", pathTimer.seconds(),
                RobotConfig.AUTO_PATH_TIMEOUT_SECONDS);
        telemetry.addData("Expected turn / actual turn", "%.1f / %.1f deg", expectedTurn,
                headingWatchdog.getUnwrappedTurnDegrees());
        telemetry.addData("Drive powers FL/FR/BL/BR", drivePowerText());
        telemetry.addData("Drive encoders FL/FR/BL/BR", driveEncoderText());
        telemetry.addData("Launcher power / intake power", "%.0f%% / %.0f%%", shotPower() * 100.0,
                activeIntakePower() * 100.0);
        telemetry.addData("Aux motor readback L1/L2/I1/I2",
                mechanisms == null ? "unavailable" : mechanisms.powerSummary());
        telemetry.addData("Total auto seconds", "%.1f", autoTimer.seconds());

        PanelsRobotView.telemetry().addData("Auto", alliance() + " / " + stageName());
        PanelsRobotView.telemetry().addData("Status", status);
        PanelsRobotView.telemetry().addData("Robot pose", poseText(pose));
        PanelsRobotView.telemetry().addData("Path active / follower", pathRunning + " / "
                + (follower == null ? "not initialized" : follower.mode()));
        PanelsRobotView.telemetry().addData("Path seconds / timeout", String.format("%.1f / %.1f",
                pathTimer.seconds(), RobotConfig.AUTO_PATH_TIMEOUT_SECONDS));
        PanelsRobotView.telemetry().addData("Turn actual / expected", String.format("%.1f / %.1f deg",
                headingWatchdog.getUnwrappedTurnDegrees(), expectedTurn));
        PanelsRobotView.telemetry().addData("Drive powers FL/FR/BL/BR", drivePowerText());
        PanelsRobotView.telemetry().addData("Drive encoders FL/FR/BL/BR", driveEncoderText());
        PanelsRobotView.telemetry().addData("Launcher / intake %", String.format("%.0f / %.0f",
                shotPower() * 100.0, activeIntakePower() * 100.0));
        PanelsRobotView.telemetry().addData("Aux motors L1/L2/I1/I2",
                mechanisms == null ? "unavailable" : mechanisms.powerSummary());
        PanelsRobotView.telemetry().addData("Total auto seconds", String.format("%.1f", autoTimer.seconds()));
        PanelsRobotView.telemetry().update(telemetry);

        if (logTimer.seconds() >= 1.0) {
            RobotLog.ii(LOG_TAG, "LIVE alliance=%s stage=%s status=%s pose=%s path=%s pathSec=%.1f turn=%.1f/%.1f",
                    alliance(), stageName(), status, poseText(pose), pathRunning, pathTimer.seconds(),
                    headingWatchdog.getUnwrappedTurnDegrees(), expectedTurn);
            logTimer.reset();
        }
    }

    private double activeIntakePower() {
        if (stage == DRIVE_TO_PICKUP || stage == COLLECT) return RobotConfig.AUTO_DEFAULT_INTAKE_POWER;
        return stage == FEED ? RobotConfig.AUTO_FEED_POWER : 0.0;
    }

    private String stageName() {
        switch (stage) {
            case DRIVE_TO_PICKUP: return "Drive to pickup";
            case COLLECT: return "Collect";
            case DRIVE_TO_HIVE: return "Drive to HIVE";
            case SPIN_UP: return "Spin up";
            case FEED: return "Shoot/feed";
            case COMPLETE: return "Complete";
            case ABORTED: return "Stopped with error";
            default: return "Init";
        }
    }

    private boolean finitePose(Pose pose) {
        return Double.isFinite(pose.x()) && Double.isFinite(pose.y()) && Double.isFinite(pose.heading());
    }

    private String poseText(Pose pose) {
        return String.format("(%.1f, %.1f, %.1f deg)", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    private String drivePowerText() {
        if (driveMotors == null) return "unavailable";
        return String.format("%.2f / %.2f / %.2f / %.2f", driveMotors[0].getPower(), driveMotors[1].getPower(),
                driveMotors[2].getPower(), driveMotors[3].getPower());
    }

    private String driveEncoderText() {
        if (driveMotors == null) return "unavailable";
        return String.format("%d / %d / %d / %d", driveMotors[0].getCurrentPosition(),
                driveMotors[1].getCurrentPosition(), driveMotors[2].getCurrentPosition(),
                driveMotors[3].getCurrentPosition());
    }

    @Override
    public void stop() {
        RobotLog.ii(LOG_TAG, "STOP stage=%s status=%s", stageName(), status);
        Scheduler.reset();
        if (mechanisms != null) mechanisms.stop();
        if (follower != null) follower.stop();
    }
}
