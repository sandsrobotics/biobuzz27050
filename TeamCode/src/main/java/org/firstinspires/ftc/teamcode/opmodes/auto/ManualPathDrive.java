package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute.Move;

import java.util.ArrayList;
import java.util.List;

/**
 * Closed-loop waypoint driving through the same Follower.manual() interface used by TeleOp.
 * Used by MatchAuto and by VKTelOp's drive-to-spot buttons (Pedro's follow() does not drive this robot).
 */
public final class ManualPathDrive {
    private static final double ARRIVE_IN = 4.0;
    private static final double HEADING_TOLERANCE_DEG = 4.0;
    private static final double MIN_TRANSLATION = 0.60;
    private static final double MAX_TRANSLATION = 0.90;
    private static final double MIN_TURN = 0.20;
    private static final double MAX_TURN = 0.60;

    private static final class Target {
        final String label;
        final double x, y, heading;
        Target(String label, double x, double y, double heading) {
            this.label = label;
            this.x = x;
            this.y = y;
            this.heading = heading;
        }
    }

    private final Follower follower;
    private final boolean blue;
    private final List<Target> targets = new ArrayList<>();
    private int targetIndex;
    private String targetLabel = "idle";
    private double forwardCommand, strafeCommand, turnCommand;

    public ManualPathDrive(Follower follower, boolean blue) {
        this.follower = follower;
        this.blue = blue;
    }

    public void begin(Move move) {
        targets.clear();
        targetIndex = 0;
        int samples = Math.max(1, (int) Math.ceil(move.length() / 8.0));
        for (int i = 0; i <= samples; i++) {
            double t = i / (double) samples;
            double[] point = move.pointAt(t);
            targets.add(new Target(move.name + " " + Math.round(t * 100) + "%",
                    point[0], point[1], move.headingAt(t)));
        }
    }

    public boolean updateMove() {
        while (targetIndex < targets.size()) {
            Target target = targets.get(targetIndex);
            Pose pose = follower.pose();
            double x = FieldConfig.rotX(blue, pose.x());
            double y = FieldConfig.rotY(blue, pose.y());
            double heading = FieldConfig.rotHeading(blue, Math.toDegrees(pose.heading()));
            double dx = target.x - x;
            double dy = target.y - y;
            double distance = Math.hypot(dx, dy);
            double headingError = normalize(target.heading - heading);

            if (distance <= ARRIVE_IN && Math.abs(headingError) <= HEADING_TOLERANCE_DEG) {
                targetIndex++;
                continue;
            }

            targetLabel = target.label;
            double forward = 0;
            double strafeLeft = 0;
            if (distance > ARRIVE_IN) {
                double angle = Math.toRadians(heading);
                double speed = Math.min(MAX_TRANSLATION,
                        Math.max(MIN_TRANSLATION, distance * 0.30));
                forward = speed * (dx * Math.cos(angle) + dy * Math.sin(angle)) / distance;
                // Positive Follower.manual strafe is left, matching the TeleOp stick mapping.
                strafeLeft = speed * (dy * Math.cos(angle) - dx * Math.sin(angle)) / distance;
            }
            double turn = turnPower(headingError);
            command(forward, strafeLeft, turn);
            return false;
        }

        targetLabel = "move complete";
        command(0, 0, 0);
        return true;
    }

    boolean turnTo(double redHeading) {
        Pose pose = follower.pose();
        double heading = FieldConfig.rotHeading(blue, Math.toDegrees(pose.heading()));
        double error = normalize(redHeading - heading);
        targetLabel = String.format(java.util.Locale.US, "turn %.0f deg (error %.1f)", redHeading, error);
        if (Math.abs(error) <= HEADING_TOLERANCE_DEG) {
            command(0, 0, 0);
            return true;
        }
        command(0, 0, turnPower(error));
        return false;
    }

    public void stop() {
        command(0, 0, 0);
        targetLabel = "stopped";
    }

    public String targetLabel() { return targetLabel; }
    double forwardCommand() { return forwardCommand; }
    double strafeCommand() { return strafeCommand; }
    double turnCommand() { return turnCommand; }

    private void command(double forward, double strafe, double turn) {
        forwardCommand = forward;
        strafeCommand = strafe;
        turnCommand = turn;
        follower.manual(forward, strafe, turn);
    }

    private static double turnPower(double error) {
        if (Math.abs(error) <= HEADING_TOLERANCE_DEG) return 0;
        double magnitude = Math.min(MAX_TURN,
                Math.max(MIN_TURN, Math.abs(error) * 0.035));
        return Math.copySign(magnitude, error);
    }

    private static double normalize(double degrees) {
        return ((degrees + 540.0) % 360.0) - 180.0;
    }
}
