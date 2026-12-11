package org.firstinspires.ftc.teamcode.opmodes.auto.route;

import java.util.Collections;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.RouteModel.*;

/** Park selection and timing helpers used by the route runner. */
public final class RoutePlanning {
    private RoutePlanning() { }

/**
 * Picks the drive to the park spot (the Human Player Loading Zone) from wherever the robot is, so
 * it never cuts diagonally across the field. It reuses the corner curves and the x = 20 lane the
 * rest of the route already drives. Works in RED coordinates; the caller converts for blue.
 */
public static final class ParkPlanner {
    private ParkPlanner() { }

    public static final double PARK_X = 18.0;
    public static final double PARK_Y = 108.0;
    public static final double PARK_HEADING_DEG = 180.0;
    /** Park step finishes this close to the spot (it then settles; see RouteRunner). */
    public static final double HANDOFF_INCHES = 0.5;

    private static final double ALREADY_THERE_INCHES = 1.5;
    private static final double LANE_MAX_X = 28.0;     // the left lane the route runs on is x = 18..20
    private static final double LANE_MIN_Y = 40.0;
    private static final double LANE_MAX_Y = 120.0;
    private static final double TOP_CORNER_MIN_Y = 90.0;
    private static final double BOTTOM_CORNER_MAX_Y = 40.0;

    /** The park step from (redX, redY), or null if the robot is already parked. */
    public static Step plan(double redX, double redY, double redHeadingDeg) {
        List<Leg> legs = legsFrom(redX, redY);
        if (legs == null) return null;
        double inches = RouteTiming.length(redX, redY, legs);
        double seconds = RouteTiming.driveSeconds(inches, RouteTiming.CAUTIOUS_SAFETY);
        return new Step("Park", Mech.NONE, legs, 0.0, HANDOFF_INCHES,
                redX, redY, redHeadingDeg, PARK_X, PARK_Y, PARK_HEADING_DEG, seconds);
    }

    /** Cautious time (seconds) to park from here; 0 if already parked. */
    public static double estimateSeconds(double redX, double redY) {
        Step park = plan(redX, redY, 0.0);
        return park == null ? 0.0 : park.estimateSeconds;
    }

    private static List<Leg> legsFrom(double x, double y) {
        if (Math.hypot(x - PARK_X, y - PARK_Y) < ALREADY_THERE_INCHES) return null;
        // Already in the left lane: straight along it, turning to face 180 on the way.
        if (x <= LANE_MAX_X && y > LANE_MIN_Y && y < LANE_MAX_Y) {
            return one(Leg.line(PARK_X, PARK_Y, PARK_HEADING_DEG));
        }
        // Top corner (Far Hive / Rear flower side): the same corner curve as the Loading Zone leg.
        if (y >= TOP_CORNER_MIN_Y) {
            return one(Leg.curve(20, 126, PARK_X, PARK_Y, PARK_HEADING_DEG));
        }
        // Bottom corner (Garden / Near Hive side): the Near Hive curve run backwards, up the x = 20 lane.
        if (y <= BOTTOM_CORNER_MAX_Y) {
            return one(Leg.curve(20, 14, PARK_X, PARK_Y, PARK_HEADING_DEG));
        }
        // Anywhere else (only reachable if bailing out mid-route): head for the park spot directly.
        return one(Leg.line(PARK_X, PARK_Y, PARK_HEADING_DEG));
    }

    private static List<Leg> one(Leg leg) {
        return Collections.singletonList(leg);
    }
}

/**
 * Rough drive-time model used ONLY by the time guard (deciding whether another block fits before
 * the auto ends). It does not drive the robot. It assumes a trapezoid speed profile using the same
 * speed limits the follower gets (RobotConfig.AUTO_MAX_*), plus a short settle at the end.
 */
public static final class RouteTiming {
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

/**
 * Decides, from the clock, whether there is still time for another block or whether the robot
 * must go park NOW. All positions are RED coordinates. Pure math, no robot objects.
 */
public static final class TimeGuard {
    /** Spare time required beyond the estimate before a new block is started. */
    private static final double START_MARGIN_SECONDS = 0.8;
    /** Spare time required beyond the park estimate before a running step is abandoned. */
    private static final double BAILOUT_MARGIN_SECONDS = 0.4;

    private final double limitSeconds;

    public TimeGuard(double limitSeconds) {
        this.limitSeconds = limitSeconds;
    }

    /** True if {@code block} and the drive to park afterwards still fit before the limit. */
    public boolean blockFits(double nowSeconds, Block block) {
        return nowSeconds + block.estimateSeconds + ParkPlanner.estimateSeconds(block.endX, block.endY)
                + START_MARGIN_SECONDS <= limitSeconds;
    }

    /** True if the robot, at (redX, redY), must stop what it is doing and park right now. */
    public boolean mustBailOut(double nowSeconds, double redX, double redY) {
        return nowSeconds + ParkPlanner.estimateSeconds(redX, redY) + BAILOUT_MARGIN_SECONDS
                >= limitSeconds;
    }

    /** One-line prediction of what will run and what will be skipped, shown during init. */
    public String summarize(Route route) {
        StringBuilder run = new StringBuilder();
        StringBuilder skip = new StringBuilder();
        double t = 0.0;
        double x = route.startX;
        double y = route.startY;
        boolean cut = false;
        for (int i = 0; i < route.blocks.size(); i++) {
            Block block = route.blocks.get(i);
            boolean fits = !cut && (i == 0 || blockFits(t, block));
            if (fits) {
                t += block.estimateSeconds;
                x = block.endX;
                y = block.endY;
                if (run.length() > 0) run.append(", ");
                run.append(block.name);
            } else {
                cut = true;
                if (skip.length() > 0) skip.append(", ");
                skip.append(block.name);
            }
        }
        t += ParkPlanner.estimateSeconds(x, y);
        return String.format(Locale.US, "est finish %.1f s | runs: %s | skips: %s | then park",
                t, run, skip.length() == 0 ? "nothing" : skip.toString());
    }
}
}
