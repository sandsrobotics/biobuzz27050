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

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/** Shared, configurable field-coordinate autonomous for both alliances. */
public abstract class BioBuzzFieldAutoBase extends OpMode {
    private static final String INTAKE_MOTOR_A = "motor2B";
    private static final String INTAKE_MOTOR_B = "motor3B";
    private static final double DEFAULT_INTAKE_POWER = 0.35;

    protected final PoseFactory poses = PoseFactory.degrees();
    protected abstract Pose startPose();
    protected abstract Pose collectionPose();
    protected abstract Pose hiveShotPose();
    protected abstract String allianceName();

    private Follower follower;
    private DcMotor intakeA;
    private DcMotor intakeB;
    private Command activePath;
    private final ElapsedTime intakeDwell = new ElapsedTime();
    private boolean runIntake = true;
    private boolean goToHive = true;
    private boolean returnToStart;
    private double intakePower = DEFAULT_INTAKE_POWER;
    private double collectSeconds = 1.0;
    private int stage;
    private boolean previousA, previousB, previousX, previousY, previousUp, previousDown;
    private String status = "Ready";

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose());
        follower.update();

        // Motor identities follow the team's current intake assumption; no other motors are touched.
        intakeA = hardwareMap.get(DcMotor.class, INTAKE_MOTOR_A);
        intakeB = hardwareMap.get(DcMotor.class, INTAKE_MOTOR_B);
        intakeA.setPower(0);
        intakeB.setPower(0);
        intakeA.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        showConfiguration();
    }

    @Override
    public void init_loop() {
        boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        if (a && !previousA) runIntake = !runIntake;
        if (b && !previousB) goToHive = !goToHive;
        if (x && !previousX) returnToStart = !returnToStart;
        if (y && !previousY) collectSeconds = Math.min(3.0, collectSeconds + 0.25);
        if (down && !previousDown) intakePower = Math.max(0.10, intakePower - 0.05);
        if (up && !previousUp) intakePower = Math.min(0.60, intakePower + 0.05);
        previousA = a; previousB = b; previousX = x; previousY = y;
        previousUp = up; previousDown = down;
        showConfiguration();
    }

    private void showConfiguration() {
        telemetry.addData("Alliance", allianceName());
        telemetry.addData("Start", poseText(startPose()));
        telemetry.addData("POLLEN pickup pose", poseText(collectionPose()));
        telemetry.addData("HIVE aiming pose", poseText(hiveShotPose()));
        telemetry.addData("Intake", "%s on %s + %s @ %.0f%%", runIntake ? "ON" : "OFF",
                INTAKE_MOTOR_A, INTAKE_MOTOR_B, intakePower * 100);
        telemetry.addData("Drive to HIVE aiming pose", goToHive ? "ON" : "OFF");
        telemetry.addData("Return to start", returnToStart ? "ON" : "OFF");
        telemetry.addData("Intake dwell", "%.2f sec", collectSeconds);
        telemetry.addLine("Init: A intake, B HIVE pose, X return; Y dwell+, dpad up/down power +/-");
        telemetry.addLine("START: robot against alliance wall, centered on the field middle seam, facing in.");
        telemetry.addLine("This assumes an 18 in robot; verify the configured size and route before running.");
        telemetry.update();
    }

    @Override
    public void start() {
        Scheduler.reset();
        follower.setPose(startPose());
        follower.update();
        stage = 1;
        status = "Driving to POLLEN pickup";
        schedulePath(startPose(), collectionPose());
    }

    private void schedulePath(Pose from, Pose to) {
        activePath = follow(follower, path(from, to));
        Scheduler.schedule(activePath);
    }

    private Path path(Pose from, Pose to) {
        return line(from, to).linear(from, to);
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        boolean pathRunning = activePath != null && Scheduler.isScheduled(activePath);

        boolean activelyCollecting = stage == 2 && runIntake
                && intakeDwell.seconds() < collectSeconds;
        if (activelyCollecting) {
            intakeA.setPower(intakePower);
            intakeB.setPower(intakePower);
        } else {
            // Every path, transition, and idle state has zero intake output.
            stopIntake();
        }

        if (!activelyCollecting) {
            if (stage == 1 && !pathRunning) {
                stage = 2;
                intakeDwell.reset();
                status = runIntake ? "Collecting POLLEN" : "Pickup skipped";
            } else if (stage == 2 && intakeDwell.seconds() >= collectSeconds) {
                if (goToHive) {
                    stage = 3;
                    status = "Driving to HIVE and turning to face CELL";
                    schedulePath(collectionPose(), hiveShotPose());
                } else if (returnToStart) {
                    stage = 4;
                    status = "Returning to start";
                    schedulePath(collectionPose(), startPose());
                } else {
                    stage = 5;
                    status = "Collection complete";
                }
            } else if (stage == 3 && !pathRunning) {
                if (returnToStart) {
                    stage = 4;
                    status = "Returning to start";
                    schedulePath(hiveShotPose(), startPose());
                } else {
                    stage = 5;
                    status = "At HIVE aiming pose; no launcher configured";
                }
            } else if (stage == 4 && !pathRunning) {
                stage = 5;
                status = "Route complete";
            }
        }
        Pose pose = follower.pose();
        telemetry.addData("Alliance / status", "%s / %s", allianceName(), status);
        telemetry.addData("Pose", "x %.1f, y %.1f, heading %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Route options", "intake %s, HIVE pose %s, return %s",
                runIntake ? "on" : "off", goToHive ? "on" : "off", returnToStart ? "on" : "off");
        telemetry.addData("Auto action", status);
        telemetry.addLine("HIVE aiming is position + heading only; this robot code has no launcher.");
        telemetry.addData("Follower", follower.mode());
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        stopIntake();
        if (follower != null) follower.stop();
    }

    private void stopIntake() {
        if (intakeA != null) intakeA.setPower(0);
        if (intakeB != null) intakeB.setPower(0);
    }

    private String poseText(Pose pose) {
        return String.format("(%.1f, %.1f, %.0f°)", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }
}
