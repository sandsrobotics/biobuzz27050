package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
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
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/**
 * A small, mechanism-free BioBuzz field practice route. The square checks
 * forward travel, strafe travel, and returning to the starting pose with Pedro + Pinpoint.
 * Disabled until the drive, localization, and short single-line path checks are verified.
 */
@Disabled
@Autonomous(name = "BioBuzz: Field Loop", group = "Pedro Practice")
public class BioBuzzFieldLoopAuto extends OpMode {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(RobotConfig.LOCAL_TEST_START_X, RobotConfig.LOCAL_TEST_START_Y,
            RobotConfig.LOCAL_TEST_START_HEADING_DEGREES);
    private final Pose forward = poses.of(
            RobotConfig.LOCAL_TEST_START_X + RobotConfig.FIELD_LOOP_LEG_INCHES,
            RobotConfig.LOCAL_TEST_START_Y, RobotConfig.LOCAL_TEST_START_HEADING_DEGREES);
    private final Pose forwardAndLeft = poses.of(
            RobotConfig.LOCAL_TEST_START_X + RobotConfig.FIELD_LOOP_LEG_INCHES,
            RobotConfig.LOCAL_TEST_START_Y + RobotConfig.FIELD_LOOP_LEG_INCHES,
            RobotConfig.LOCAL_TEST_START_HEADING_DEGREES);
    private final Pose left = poses.of(RobotConfig.LOCAL_TEST_START_X,
            RobotConfig.LOCAL_TEST_START_Y + RobotConfig.FIELD_LOOP_LEG_INCHES,
            RobotConfig.LOCAL_TEST_START_HEADING_DEGREES);

    private Follower follower;

    private Path path(Pose from, Pose to) {
        return line(from, to).linear(from, to);
    }

    private Command route() {
        return sequential(
                follow(follower, path(start, forward)),
                follow(follower, path(forward, forwardAndLeft)),
                follow(follower, path(forwardAndLeft, left)),
                follow(follower, path(left, start))
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        telemetry.addLine("BioBuzz local-frame practice loop (no mechanisms)");
        telemetry.addData("Route", "forward/left/back/right %.0f in each",
                RobotConfig.FIELD_LOOP_LEG_INCHES);
        telemetry.addLine("Run only after localization and the short straight path are verified.");
        telemetry.addData("Start pose", "(0, 0, 0 deg) is the robot's current position");
        telemetry.update();
    }

    @Override
    public void start() {
        Scheduler.reset();
        follower.setPose(start);
        follower.update();
        Scheduler.schedule(route());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        Pose pose = follower.pose();
        telemetry.addData("Target loop size (in)", RobotConfig.FIELD_LOOP_LEG_INCHES);
        telemetry.addData("X (in)", pose.x());
        telemetry.addData("Y (in)", pose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(pose.heading()));
        telemetry.addData("Follower mode", follower.mode());
        telemetry.addLine("Expected finish: near X=0, Y=0, heading=0 deg");
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (follower != null) {
            follower.stop();
        }
    }
}
