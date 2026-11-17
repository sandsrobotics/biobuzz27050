package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * Safe first pathing check: a short 12-inch line. Disabled until motor mapping, odometry,
 * start pose, and a clear test area have been confirmed on the robot.
 */
@Disabled
@Autonomous(name = "Pedro: Straight Line Check", group = "Pedro Tuning")
public class PedroStraightLineTest extends OpMode {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose startPose = poses.of(RobotConfig.LOCAL_TEST_START_X,
            RobotConfig.LOCAL_TEST_START_Y, RobotConfig.LOCAL_TEST_START_HEADING_DEGREES);
    private final Pose testEnd = poses.of(
            RobotConfig.LOCAL_TEST_START_X + RobotConfig.STRAIGHT_LINE_TEST_DISTANCE_INCHES,
            RobotConfig.LOCAL_TEST_START_Y, RobotConfig.LOCAL_TEST_START_HEADING_DEGREES);

    private Follower follower;

    private Path testPath() {
        return line(startPose, testEnd).linear(startPose, testEnd);
    }

    private Command routine() {
        return sequential(follow(follower, testPath()));
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
        telemetry.addLine("Pedro configured. Confirm the robot is safely supported before enabling.");
        telemetry.addData("Starting pose", "x=0, y=0, heading=0 deg");
    }

    @Override
    public void start() {
        schedule(routine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        Pose pose = follower.pose();
        telemetry.addData("X (in)", pose.x());
        telemetry.addData("Y (in)", pose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(pose.heading()));
        telemetry.addData("Follower mode", follower.mode());
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
    }
}
