package org.firstinspires.ftc.teamcode.opmodes.auto.route;

import java.util.Collections;
import java.util.List;

/**
 * Picks the drive to the park spot (the Human Player Loading Zone) from wherever the robot is, so
 * it never cuts diagonally across the field. It reuses the corner curves and the x = 20 lane the
 * rest of the route already drives. Works in RED coordinates; the caller converts for blue.
 */
public final class ParkPlanner {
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
