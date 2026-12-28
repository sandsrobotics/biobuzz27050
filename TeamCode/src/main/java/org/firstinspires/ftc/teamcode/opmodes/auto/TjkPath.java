package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import android.util.Log;
import java.util.Locale;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PanelsRobotView;

@Autonomous(name = "TjkPath", group = "Autonomous")
public class TjkPath extends LinearOpMode {

    private static final double TEST_MAX_VELOCITY = 60.0;   // in/s
    private static final double TEST_MAX_DECELERATION = 45.0;

    private Follower follower;
    private int segment;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.372, 7.6927, 90);
    private final Pose path1 = poseFactory.of(30.1542, 44.5343, 164.2645);
    private final Pose path1Control1 = poseFactory.of(59.1729, 36.3581, 0);
    private final Pose point2 = poseFactory.of(46.5407, 107.336, 0);
    private final Pose point2Control1 = poseFactory.of(1.9433, 139.5845, 0);
    private final Pose point3 = poseFactory.of(71.3905, 120.3844, 0);
    private final Pose point3Control1 = poseFactory.of(70.2735, 134.2716, 0);
    private final Pose point3Segment1Start = poseFactory.of(71.3905, 120.3844, 0);
    private final Pose point3Segment1End = poseFactory.of(71.3905, 120.3844, 0);
    private final Pose point4 = poseFactory.of(71.2296, 12.6397, -90.0856);
    private final Pose point5 = poseFactory.of(101.1971, 20.2673, 148.6444);
    private final Pose point5Control1 = poseFactory.of(81.5541, 32.2366, 0);
    private final Pose point6 = poseFactory.of(119.5331, 92.9146, -104.1655);
    private final Pose point7 = poseFactory.of(124.8136, 108.2652, -0.9122);
    private final Pose point7Control1 = poseFactory.of(103.1992, 108.6094, 0);
    private final Pose point8 = poseFactory.of(130.094, 123.6159, -108.9827);

    /** A segment also counts as finished this close to its end: weak strafing can leave Pedro just short forever. */
    private static final double ARRIVE_IN = 2.5;

    private Command drive(Path path, Pose end) {
        return follow(follower, path).setDone(() -> !follower.following()
                || Math.hypot(end.x() - follower.pose().x(), end.y() - follower.pose().y()) < ARRIVE_IN);
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> segment = 1), drive(path1(), path1),
                instant(() -> segment = 2), drive(path2(), point2),
                instant(() -> segment = 3), drive(path3(), point3),
                instant(() -> segment = 4), drive(path4(), point4),
                instant(() -> segment = 5), drive(path5(), point5),
                instant(() -> segment = 6), drive(path6(), point6),
                instant(() -> segment = 7), drive(path7(), point7),
                instant(() -> segment = 8), drive(path8(), point8)
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.createWithCaps(hardwareMap, TEST_MAX_VELOCITY, TEST_MAX_DECELERATION);
        follower.setPose(start);
        follower.update();

        waitForStart();
        ElapsedTime runTime = new ElapsedTime();
        double lastLog = 0;
        double lastPanels = 0;
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            // DIAGNOSTIC: adb logcat -s TjkDebug. Every loop for the first second, then 5 times a second.
            double t = runTime.seconds();
            if (t < 1.0 || t - lastLog >= 0.2) {
                lastLog = t;
                Pose p = follower.pose();
                Log.d("TjkDebug", String.format(Locale.US,
                        "t=%.3f mode=%s segment=%d x=%.2f y=%.2f h=%.1f vel=%.1f remaining=%.1f volts=%.2f drive=%s",
                        t, follower.mode(), segment,
                        p.x(), p.y(), Math.toDegrees(p.heading()), follower.velocity().toVector2D().magnitude(),
                        follower.currentPath() == null ? -1.0 : follower.distanceToEndpoint(),
                        hardwareMap.voltageSensor.iterator().next().getVoltage(), follower.drivetrain.debug()));
            }

            // Robot marker on the Panels field, 5 times a second (drawing is slow).
            if (t - lastPanels >= 0.2) {
                lastPanels = t;
                PanelsRobotView.publishMatch("Red", follower.pose(), false);
            }

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Segment", segment);
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).tangent();
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).heading(Interpolator.piecewise().until(1, Interpolator.linear(point3Segment1Start, point3Segment1End)));
    }

    public Path path4() {
        return Paths.line(point3, point4).tangent();
    }

    public Path path5() {
        return Paths.curve(point4, point5Control1, point5).reverseTangent();
    }

    public Path path6() {
        return Paths.line(point5, point6).reverseTangent();
    }

    public Path path7() {
        return Paths.curve(point6, point7Control1, point7).tangent();
    }

    public Path path8() {
        return Paths.line(point7, point8).reverseTangent();
    }
}

