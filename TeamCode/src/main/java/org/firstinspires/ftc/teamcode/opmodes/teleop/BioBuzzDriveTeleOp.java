package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PanelsRobotView;
import org.firstinspires.ftc.teamcode.subsystems.AuxiliaryMotors;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSpeed;
import org.firstinspires.ftc.teamcode.subsystems.TurretAim;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/** One-controller mecanum drive, signed intake pair, launcher, and Pedro path macros. */
@TeleOp(name = "BioBuzzDriveTeleOp", group = "BioBuzz")
public class BioBuzzDriveTeleOp extends OpMode {
    private static final double MECHANISM_TRIGGER_THRESHOLD = 0.05;
    private static final double SHOOT_TRIGGER_THRESHOLD = 0.10;

    private Follower follower;
    private AuxiliaryMotors auxiliaryMotors;
    private Limelight3A limelight;
    private TurretAim turretAim;
    private Command activePath;
    private final ElapsedTime launcherSpinTimer = new ElapsedTime();
    private boolean launcherWasRunning;
    private boolean hasSmoothedTargetTx;
    private double smoothedTargetTx;
    private boolean launcherPreSpin;
    private boolean previousPreSpinButton;
    private boolean previousDpadUp;
    private boolean previousDpadDown;
    private boolean previousDpadLeft;
    private boolean previousDpadRight;
    private boolean previousA;
    private boolean previousX;
    private boolean previousAllianceRed;
    private boolean previousAllianceBlue;
    private String allianceName = "Blue";
    private String driveAction = "Manual";

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose());
        auxiliaryMotors = new AuxiliaryMotors(hardwareMap);
        turretAim = new TurretAim(hardwareMap);
        limelight = hardwareMap.tryGet(Limelight3A.class, RobotConfig.LIMELIGHT);
        if (limelight != null) {
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(RobotConfig.LIMELIGHT_HIVE_PIPELINE);
            limelight.start();
        }
        telemetry.addLine("Drive practice ready; default start is BLUE");
        telemetry.addLine("Init only: A selects Red, B selects Blue. Place nose toward field center.");
        telemetry.addData("Drive motors FL/FR, BL/BR", "%s / %s, %s / %s",
                RobotConfig.FRONT_LEFT_MOTOR, RobotConfig.FRONT_RIGHT_MOTOR,
                RobotConfig.BACK_LEFT_MOTOR, RobotConfig.BACK_RIGHT_MOTOR);
        telemetry.addLine("Robot-centric mecanum: left stick drives, right stick X turns");
        telemetry.addLine("Hold gamepad 1 left bumper for 35% precision speed");
        telemetry.addLine("Release sticks to stop; pose is from the Pinpoint");
        telemetry.addData("Limelight", limelight == null ? "not configured" : "pipeline %d (HIVE)",
                RobotConfig.LIMELIGHT_HIVE_PIPELINE);
        telemetry.addData("Turret actuator", "%s (%s)", turretAim.deviceName(),
                turretAim.isAvailable() ? "ready" : "not mapped by a name containing turret");
        if (!turretAim.isAvailable()) telemetry.addData("Mapped actuators", turretAim.mapSummary());
        telemetry.addLine("ONE CONTROLLER: left trigger intakes; right trigger shoots (auto feeds after spin-up)");
        telemetry.addLine("You can drive and use intake/shoot triggers together");
        telemetry.addLine("Y toggles launcher pre-spin; right bumper reverses intake; B reverses launcher");
        telemetry.addData("Launcher pair / direction sign", "%s + %s / %.0f",
                RobotConfig.LAUNCHER_MOTOR_1, RobotConfig.LAUNCHER_MOTOR_2,
                RobotConfig.LAUNCHER_DIRECTION_SIGN);
        telemetry.addData("Intake pair / intake command signs", "%s - / %s +",
                RobotConfig.INTAKE_MOTOR_1, RobotConfig.INTAKE_MOTOR_2);
        telemetry.addData("Gamepad 1 D-pad / A", "%.0fin moves and square; X cancels",
                RobotConfig.TELEOP_PATH_DISTANCE_INCHES);
        PanelsRobotView.publish(allianceName, startPose());
        PanelsRobotView.telemetry().addData("TeleOp", "Pick alliance in init; pose shown on field");
        PanelsRobotView.telemetry().addData("Alliance", allianceName);
        PanelsRobotView.telemetry().update(telemetry);
    }

    @Override
    public void init_loop() {
        boolean red = gamepad1.a;
        boolean blue = gamepad1.b;
        if (red && !previousAllianceRed) allianceName = "Red";
        if (blue && !previousAllianceBlue) allianceName = "Blue";
        previousAllianceRed = red;
        previousAllianceBlue = blue;
        telemetry.addData("Selected alliance", allianceName);
        telemetry.addLine("A = Red, B = Blue. Set robot against chosen wall, centered on Y=72 seam.");
        telemetry.addLine("Place the front of the robot pointing inward toward the field center.");
        telemetry.addLine("After START: left trigger intake, right trigger shoot/feed; sticks still drive.");
        PanelsRobotView.publish(allianceName, follower.pose());
        PanelsRobotView.telemetry().addData("Selected alliance", allianceName);
        PanelsRobotView.telemetry().addData("Start pose", String.format("%.0f, %.0f, %.0f deg",
                startPose().x(), startPose().y(), Math.toDegrees(startPose().heading())));
        PanelsRobotView.telemetry().update(telemetry);
    }

    @Override
    public void start() {
        follower.setPose(startPose());
        follower.update();
        launcherPreSpin = false;
        launcherWasRunning = false;
        launcherSpinTimer.reset();
    }

    private Pose startPose() {
        if ("Red".equals(allianceName)) {
            return new Pose(RobotConfig.RED_START_X, RobotConfig.RED_START_Y,
                    Math.toRadians(RobotConfig.RED_START_HEADING_DEGREES));
        }
        return new Pose(RobotConfig.BLUE_START_X, RobotConfig.BLUE_START_Y,
                Math.toRadians(RobotConfig.BLUE_START_HEADING_DEGREES));
    }

    @Override
    public void loop() {
        handlePathShortcuts();
        Scheduler.execute();

        double forwardInput = applyDeadband(-gamepad1.left_stick_y);
        double lateralInput = applyDeadband(-gamepad1.left_stick_x);
        double turnInput = applyDeadband(-gamepad1.right_stick_x);
        LLResult vision = limelight == null ? null : limelight.getLatestResult();
        LLResultTypes.FiducialResult hiveTag = findLargestHiveTag(vision);
        boolean targetVisible = hiveTag != null;
        double targetTx = Double.NaN;
        if (targetVisible) {
            double observedTx = hiveTag.getTargetXDegrees();
            smoothedTargetTx = hasSmoothedTargetTx
                    ? 0.5 * observedTx + 0.5 * smoothedTargetTx : observedTx;
            hasSmoothedTargetTx = true;
            targetTx = smoothedTargetTx;
        } else {
            hasSmoothedTargetTx = false;
        }
        double aimTurn = 0.0;
        if (!turretAim.isAvailable() && targetVisible && Math.abs(turnInput) == 0.0
                && Math.abs(targetTx) > RobotConfig.TELEOP_AIM_TX_DEADBAND_DEGREES) {
            aimTurn = clip(targetTx * RobotConfig.TELEOP_AIM_TURN_GAIN,
                    -RobotConfig.TELEOP_AIM_MAX_TURN, RobotConfig.TELEOP_AIM_MAX_TURN);
        }
        double commandedTurn = turnInput != 0.0 ? turnInput : aimTurn;
        if (turretAim.isAvailable()) {
            if (targetVisible) turretAim.track(targetTx);
            else turretAim.stop();
        }
        boolean manualDriveRequested = forwardInput != 0 || lateralInput != 0 || turnInput != 0;
        boolean pathRunning = activePath != null && Scheduler.isScheduled(activePath);
        if (manualDriveRequested) {
            cancelPath();
            pathRunning = false;
        } else if (!pathRunning) {
            activePath = null;
        }
        if (!pathRunning) {
            double scale = gamepad1.left_bumper ? RobotConfig.TELEOP_SLOW_MODE_SCALE : 1.0;
            follower.manual(forwardInput * scale, lateralInput * scale, commandedTurn * scale);
            if (manualDriveRequested) {
                driveAction = gamepad1.left_bumper ? "Manual slow" : "Manual";
            } else if (driveAction.startsWith("Pedro")) {
                driveAction = "Path complete";
            }
        }
        follower.update();

        Pose pose = follower.pose();
        PanelsRobotView.publish(allianceName, pose);
        double tagDistance = targetVisible ? distanceToTagInches(hiveTag) : Double.NaN;
        double shotDistance = Double.isFinite(tagDistance) && tagDistance > 0.0
                ? tagDistance : distanceToHiveCenter(pose);
        boolean shootRequested = gamepad1.right_trigger > SHOOT_TRIGGER_THRESHOLD;
        double manualIntake = gamepad1.left_trigger > MECHANISM_TRIGGER_THRESHOLD
                ? gamepad1.left_trigger : 0.0;

        boolean preSpinButton = gamepad1.y;
        if (preSpinButton && !previousPreSpinButton) launcherPreSpin = !launcherPreSpin;
        previousPreSpinButton = preSpinButton;

        boolean reverseLauncher = gamepad1.b;
        double launcherRpm = reverseLauncher ? -RobotConfig.TELEOP_LAUNCHER_REVERSE_RPM
                : (shootRequested || launcherPreSpin
                ? LauncherSpeed.targetTeleOpRpmForDistance(shotDistance) : 0.0);
        if (launcherRpm > 0.0) {
            if (!launcherWasRunning) launcherSpinTimer.reset();
            launcherWasRunning = true;
        } else {
            launcherWasRunning = false;
        }

        boolean feedReady = shootRequested && launcherRpm > 0.0
                && launcherSpinTimer.seconds() >= RobotConfig.AUTO_SHOOTER_SPINUP_SECONDS;
        double intakePower;
        if (shootRequested) {
            // The same pair collects at trigger power, then switches to the steady transfer RPM.
            intakePower = manualIntake;
        } else if (gamepad1.right_bumper && manualIntake == 0.0) {
            intakePower = -1.0;
        } else {
            intakePower = manualIntake;
        }
        double transferRpm = feedReady ? RobotConfig.TELEOP_TRANSFER_RPM : 0.0;
        auxiliaryMotors.setMechanism(launcherRpm, intakePower, transferRpm);

        telemetry.addData("Drive mode", gamepad1.left_bumper ? "Slow" : "Full");
        telemetry.addData("X (in)", pose.x());
        telemetry.addData("Y (in)", pose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(pose.heading()));
        telemetry.addData("Drive action", driveAction);
        telemetry.addData("Follower mode", follower.mode());
        telemetry.addData("Gamepad 1 input", "forward %.2f, strafe %.2f, turn %.2f",
                forwardInput, lateralInput, turnInput);
        telemetry.addData("Launcher target / intake command", "%.0f RPM / %.0f%%",
                launcherRpm, intakePower * 100.0);
        telemetry.addData("Launcher actual RPM / intake motor powers", auxiliaryMotors.speedSummary());
        telemetry.addData("Intake signs", "%s %.2f / %s %.2f",
                RobotConfig.INTAKE_MOTOR_1, -intakePower,
                RobotConfig.INTAKE_MOTOR_2, intakePower);
        telemetry.addData("Shot / feed / pre-spin", "%s / %s / %s",
                shootRequested ? "held" : "off", feedReady ? "feeding" : "spin-up / off",
                launcherPreSpin ? "on" : "off");
        telemetry.addData("Transfer target", "%.0f RPM", transferRpm);
        telemetry.addData("Spin-up seconds", "%.1f / %.1f", launcherSpinTimer.seconds(),
                RobotConfig.AUTO_SHOOTER_SPINUP_SECONDS);
        telemetry.addData("Hive tag / aim", targetVisible ? "%d; tx %.1f°, turret %s" : "not detected; turret stopped",
                targetVisible ? hiveTag.getFiducialId() : 0, targetTx,
                turretAim.isAvailable() ? turretAim.deviceName() : "unmapped");
        telemetry.addData("Shot range / selected speed", "%.1f in / %.0f RPM",
                shotDistance, LauncherSpeed.targetRpmForDistance(shotDistance));
        PanelsRobotView.telemetry().addData("Alliance", allianceName);
        PanelsRobotView.telemetry().addData("Drive / action", driveAction);
        PanelsRobotView.telemetry().addData("Robot pose", String.format("%.1f, %.1f, %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        PanelsRobotView.telemetry().addData("Limelight", limelight == null ? "not mapped" :
                (targetVisible ? "HIVE tag " + hiveTag.getFiducialId() + ", tx "
                        + String.format("%.1f deg", targetTx) : "no HIVE tag detected"));
        PanelsRobotView.telemetry().addData("Shooter target / intake", String.format("%.0f RPM / %.0f%%",
                launcherRpm, intakePower * 100.0));
        PanelsRobotView.telemetry().addData("Launcher actual RPM", auxiliaryMotors.speedSummary());
        PanelsRobotView.telemetry().update(telemetry);
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (follower != null) {
            follower.stop();
        }
        if (auxiliaryMotors != null) {
            auxiliaryMotors.stop();
        }
        if (limelight != null) {
            limelight.stop();
        }
        if (turretAim != null) turretAim.stop();
    }

    private double applyDeadband(double input) {
        return Math.abs(input) < RobotConfig.TELEOP_STICK_DEADBAND ? 0.0 : input;
    }

    private double buttonAxis(boolean positive, boolean negative) {
        if (positive == negative) return 0.0;
        return positive ? 1.0 : -1.0;
    }

    private double distanceToHiveCenter(Pose pose) {
        return Math.hypot(pose.x() - RobotConfig.FIELD_CENTER_X,
                pose.y() - RobotConfig.FIELD_CENTER_Y);
    }

    private LLResultTypes.FiducialResult findLargestHiveTag(LLResult result) {
        if (result == null || !result.isValid()
                || result.getStaleness() > RobotConfig.TELEOP_LIMELIGHT_MAX_STALENESS_MS) return null;
        LLResultTypes.FiducialResult best = null;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id < RobotConfig.BIOBUZZ_HIVE_TAG_MIN_ID
                    || id > RobotConfig.BIOBUZZ_HIVE_TAG_MAX_ID) continue;
            if (best == null || tag.getTargetArea() > best.getTargetArea()) best = tag;
        }
        return best;
    }

    private double distanceToTagInches(LLResultTypes.FiducialResult tag) {
        Pose3D target = tag.getTargetPoseCameraSpace();
        if (target == null || target.getPosition() == null) return Double.NaN;
        Position position = target.getPosition().toUnit(DistanceUnit.INCH);
        return Math.sqrt(position.x * position.x + position.y * position.y + position.z * position.z);
    }

    private double clip(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }

    private void handlePathShortcuts() {
        boolean dpadUp = gamepad1.dpad_up;
        boolean dpadDown = gamepad1.dpad_down;
        boolean dpadLeft = gamepad1.dpad_left;
        boolean dpadRight = gamepad1.dpad_right;
        boolean a = gamepad1.a;
        boolean x = gamepad1.x;

        if (x && !previousX) {
            cancelPath();
        } else if (a && !previousA) {
            scheduleSquare();
        } else if (dpadUp && !previousDpadUp) {
            scheduleRelativeMove(RobotConfig.TELEOP_PATH_DISTANCE_INCHES, 0.0, "Pedro forward");
        } else if (dpadDown && !previousDpadDown) {
            scheduleRelativeMove(-RobotConfig.TELEOP_PATH_DISTANCE_INCHES, 0.0, "Pedro backward");
        } else if (dpadLeft && !previousDpadLeft) {
            scheduleRelativeMove(0.0, RobotConfig.TELEOP_PATH_DISTANCE_INCHES, "Pedro left");
        } else if (dpadRight && !previousDpadRight) {
            scheduleRelativeMove(0.0, -RobotConfig.TELEOP_PATH_DISTANCE_INCHES, "Pedro right");
        }

        previousDpadUp = dpadUp;
        previousDpadDown = dpadDown;
        previousDpadLeft = dpadLeft;
        previousDpadRight = dpadRight;
        previousA = a;
        previousX = x;
    }

    private void scheduleRelativeMove(double forwardInches, double leftInches, String action) {
        Pose start = follower.pose();
        Pose target = offsetFrom(start, forwardInches, leftInches);
        Scheduler.reset();
        follower.stop();
        activePath = follow(follower, path(start, target));
        Scheduler.schedule(activePath);
        driveAction = action;
    }

    private void scheduleSquare() {
        Pose start = follower.pose();
        double distance = RobotConfig.TELEOP_PATH_DISTANCE_INCHES;
        Pose forward = offsetFrom(start, distance, 0.0);
        Pose forwardLeft = offsetFrom(start, distance, distance);
        Pose left = offsetFrom(start, 0.0, distance);
        Scheduler.reset();
        follower.stop();
        activePath = sequential(
                follow(follower, path(start, forward)),
                follow(follower, path(forward, forwardLeft)),
                follow(follower, path(forwardLeft, left)),
                follow(follower, path(left, start))
        );
        Scheduler.schedule(activePath);
        driveAction = "Pedro square";
    }

    private Path path(Pose from, Pose to) {
        return line(from, to).linear(from, to);
    }

    private Pose offsetFrom(Pose pose, double forward, double left) {
        double heading = pose.heading();
        double x = pose.x() + forward * Math.cos(heading) - left * Math.sin(heading);
        double y = pose.y() + forward * Math.sin(heading) + left * Math.cos(heading);
        return new Pose(x, y, heading);
    }

    private void cancelPath() {
        Scheduler.reset();
        activePath = null;
        if (follower != null) follower.stop();
        driveAction = "Canceled / stopped";
    }
}
