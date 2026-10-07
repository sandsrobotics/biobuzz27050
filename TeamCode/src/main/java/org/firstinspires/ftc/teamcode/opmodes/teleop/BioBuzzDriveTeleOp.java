package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AuxiliaryMotors;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/** Driver practice: manual mecanum drive, four auxiliary motors, and short Pedro path macros. */
@TeleOp(name = "StartTeleOp", group = "BioBuzz")
public class BioBuzzDriveTeleOp extends OpMode {
    private static final double SLOW_MODE_SCALE = 0.35;
    private static final double STICK_DEADBAND = 0.05;

    private Follower follower;
    private AuxiliaryMotors auxiliaryMotors;
    private Command activePath;
    private boolean previousDpadUp;
    private boolean previousDpadDown;
    private boolean previousDpadLeft;
    private boolean previousDpadRight;
    private boolean previousA;
    private boolean previousX;
    private String driveAction = "Manual";

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        auxiliaryMotors = new AuxiliaryMotors(hardwareMap);
        telemetry.addLine("Drive practice ready");
        telemetry.addLine("Robot-centric mecanum: left stick drives, right stick X turns");
        telemetry.addLine("Hold gamepad 1 left bumper for 35% precision speed");
        telemetry.addLine("Release sticks to stop; pose is from the Pinpoint");
        telemetry.addLine("Gamepad 2 A/X: motor0B; B/Y: motor1B (+/- at full power)");
        telemetry.addLine("Gamepad 2 D-pad up/down: motor2B; left/right: motor3B (+/-)");
        telemetry.addLine("Gamepad 1 D-pad: 12in forward/back/strafe; A: 12in square; X: cancel");
        telemetry.update();
    }

    @Override
    public void loop() {
        handlePathShortcuts();
        follower.update();
        Scheduler.execute();

        double forwardInput = applyDeadband(-gamepad1.left_stick_y);
        double lateralInput = applyDeadband(gamepad1.left_stick_x);
        double turnInput = applyDeadband(gamepad1.right_stick_x);
        boolean manualDriveRequested = forwardInput != 0 || lateralInput != 0 || turnInput != 0;
        boolean pathRunning = activePath != null && Scheduler.isScheduled(activePath);
        if (manualDriveRequested) {
            cancelPath();
            pathRunning = false;
        } else if (!pathRunning) {
            activePath = null;
        }
        if (!pathRunning) {
            double scale = gamepad1.left_bumper ? SLOW_MODE_SCALE : 1.0;
            follower.manual(forwardInput * scale, lateralInput * scale, turnInput * scale);
            if (manualDriveRequested) {
                driveAction = gamepad1.left_bumper ? "Manual slow" : "Manual";
            } else if (driveAction.startsWith("Pedro")) {
                driveAction = "Path complete";
            }
        }

        auxiliaryMotors.setPowers(
                buttonAxis(gamepad2.a, gamepad2.x),
                buttonAxis(gamepad2.b, gamepad2.y),
                buttonAxis(gamepad2.dpad_up, gamepad2.dpad_down),
                buttonAxis(gamepad2.dpad_left, gamepad2.dpad_right)
        );

        Pose pose = follower.pose();
        telemetry.addData("Drive mode", gamepad1.left_bumper ? "Slow" : "Full");
        telemetry.addData("X (in)", pose.x());
        telemetry.addData("Y (in)", pose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(pose.heading()));
        telemetry.addData("Drive action", driveAction);
        telemetry.addData("Auxiliary motors", "full power; hold buttons to run");
        telemetry.update();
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
    }

    private double applyDeadband(double input) {
        return Math.abs(input) < STICK_DEADBAND ? 0.0 : input;
    }

    private double buttonAxis(boolean positive, boolean negative) {
        if (positive == negative) return 0.0;
        return positive ? 1.0 : -1.0;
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
            scheduleRelativeMove(12.0, 0.0, "Pedro +12in forward");
        } else if (dpadDown && !previousDpadDown) {
            scheduleRelativeMove(-12.0, 0.0, "Pedro -12in forward");
        } else if (dpadLeft && !previousDpadLeft) {
            scheduleRelativeMove(0.0, 12.0, "Pedro +12in left");
        } else if (dpadRight && !previousDpadRight) {
            scheduleRelativeMove(0.0, -12.0, "Pedro +12in right");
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
        Pose forward = offsetFrom(start, 12.0, 0.0);
        Pose forwardLeft = offsetFrom(start, 12.0, 12.0);
        Pose left = offsetFrom(start, 0.0, 12.0);
        Scheduler.reset();
        follower.stop();
        activePath = sequential(
                follow(follower, path(start, forward)),
                follow(follower, path(forward, forwardLeft)),
                follow(follower, path(forwardLeft, left)),
                follow(follower, path(left, start))
        );
        Scheduler.schedule(activePath);
        driveAction = "Pedro 12in square";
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
