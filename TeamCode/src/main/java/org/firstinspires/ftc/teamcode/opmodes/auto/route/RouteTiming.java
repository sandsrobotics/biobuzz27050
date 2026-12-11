package org.firstinspires.ftc.teamcode.opmodes.auto.route;

import org.firstinspires.ftc.teamcode.RobotConfig;

import java.util.List;

/**
 * Rough drive-time model used ONLY by the time guard (deciding whether another block fits before
 * the auto ends). It does not drive the robot. It assumes a trapezoid speed profile using the same
 * speed limits the follower gets (RobotConfig.AUTO_MAX_*), plus a short settle at the end.
 */
public final class RouteTiming {
    private RouteTiming() { }

    /** Time added to every drive for the robot to settle at the end of its path. */
    public static final double SETTLE_SECONDS = 0.25;
    /** Padding for the park drive and the bail-out check, which must never run late. */
    public static final double CAUTIOUS_SAFETY = 1.15;
    /** Blocks use the raw estimate: the bail-out guarantees the park if a block runs long. */
    public static final double BLOCK_SAFETY = 1.0;

    /** Total length in inches of a chain of legs that starts at (startX, startY). */
    public static double length(double startX, double startY, List<Leg> legs) {
        double total = 0.0;
        double x = startX;
        double y = startY;
        for (Leg leg : legs) {
            total += leg.lengthFrom(x, y);
            x = leg.x;
            y = leg.y;
        }
        return total;
    }

    /** Seconds to drive {@code inches} from a standstill to a standstill, times {@code safety}. */
    public static double driveSeconds(double inches, double safety) {
        double v = RobotConfig.AUTO_MAX_VELOCITY;
        double a = RobotConfig.AUTO_MAX_ACCELERATION;
        double d = RobotConfig.AUTO_MAX_DECELERATION;
        double rampDistance = v * v / 2.0 * (1.0 / a + 1.0 / d);
        double seconds = inches >= rampDistance
                ? inches / v + v / (2.0 * a) + v / (2.0 * d)
                : Math.sqrt(2.0 * inches * (1.0 / a + 1.0 / d));
        return seconds * safety + SETTLE_SECONDS;
    }
}
