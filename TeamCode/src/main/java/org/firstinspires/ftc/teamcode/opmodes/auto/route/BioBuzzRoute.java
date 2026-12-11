package org.firstinspires.ftc.teamcode.opmodes.auto.route;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.RobotConfig;

/**
 * THE BIOBUZZ AUTONOMOUS ROUTE. This is the file to edit to change what the robot does.
 *
 * Everything is written in RED coordinates (inches, degrees, field is 144 x 144, +x right, +y up).
 * Blue is generated automatically by rotating the whole route 180 degrees about the field center.
 * The same geometry is in paths/BioBuzz_Red_Auto.pp for the Pedro visualizer.
 *
 * How to read it: a route is a list of BLOCKS; a block is a list of STEPS.
 *   drive(name, mechanisms, handoff, legs...)  drive the legs as one smooth path
 *   pause(name, seconds, mechanisms)            stand still while mechanisms run
 *
 * Leg types (the robot's nose does what the name says):
 *   line / curve                 heading turns steadily to the leg's heading while driving
 *   lineFacing / curveFacing     heading stays at the leg's heading the whole way
 *
 * Handoff: how many inches from the end of a drive the NEXT step may begin. Use STOP (0) to wait
 * until the robot has fully stopped; use 1 to 2 when the next step is just a pause, so the robot
 * does not waste time creeping the last inch.
 *
 * Before each block the time guard checks that the block and the drive to the park spot still fit
 * in the 30 s auto. If not, the remaining blocks are skipped and the robot parks. Blocks are in
 * priority order, so the LAST ones are the ones that get dropped first.
 */
public final class BioBuzzRoute {
    private BioBuzzRoute() { }

    // Start pose (red). Telemetry shows the pose to place the robot at; blue is mirrored.
    public static final double START_X = 59.25;
    public static final double START_Y = 14.0;
    public static final double START_HEADING_DEG = 90.0;

    // Mechanism run times (seconds). Trim these first if the time guard is skipping blocks.
    private static final double PRELOAD_SHOT_SECONDS = 3.0;
    private static final double GARDEN_DWELL_SECONDS = 2.0;
    private static final double HIVE_SHOT_SECONDS = 1.5;
    private static final double LOADING_WAIT_SECONDS = 1.0;
    private static final double FLOWER_PLACEMENT_SECONDS = 0.75;
    private static final double POLLEN_PICKUP_SECONDS = 1.0;

    // Garden sweep line. The .pp used 9 (robot edge exactly on the wall); 10 leaves 1 in of margin.
    private static final double GARDEN_Y = 10.0;

    private static final double STOP = 0.0;

    public static Route build() {
        return Route.builder(START_X, START_Y, START_HEADING_DEG)

                // 1. Preload, shot from the start pose. The launcher is cold, so feeding waits for
                //    spin-up (RobotConfig.AUTO_SHOOTER_SPINUP_SECONDS).
                .block("Preload")
                .pause("Preload shot", PRELOAD_SHOT_SECONDS, Mech.LAUNCH | Mech.FEED)

                // 2. Garden. Hop up 6 in while turning 90 -> 180 (clear of the wall) and STOP so the
                //    turn is finished, then curve down onto the wall line and sweep it straight.
                .block("Garden")
                .drive("Garden entry", Mech.INTAKE, STOP,
                        Leg.line(59.25, 20, 180))
                .drive("Garden sweep", Mech.INTAKE, 2.0,
                        Leg.curveFacing(59.25, GARDEN_Y, 50.25, GARDEN_Y, 180),
                        Leg.lineFacing(11.5, GARDEN_Y, 180))
                .pause("Garden dwell", GARDEN_DWELL_SECONDS, Mech.INTAKE)

                // 3. Far Hive. Short approach, then one long curve while the heading turns 180 -> 270.
                //    The launcher pre-spins on the way so the shot starts the moment we arrive.
                .block("Far Hive")
                .drive("Far Hive", Mech.LAUNCH, 1.0,
                        Leg.lineFacing(20, 14, 180),
                        Leg.curve(20, 126, 59.25, 126, 270))
                .pause("Far Hive shot", HIVE_SHOT_SECONDS, Mech.LAUNCH | Mech.FEED)

                // 4. Loading Zone.
                .block("Loading Zone")
                .drive("Loading Zone", Mech.INTAKE, 2.0,
                        Leg.curve(20, 126, 18, 108, 180))
                .pause("Loading wait", LOADING_WAIT_SECONDS, Mech.INTAKE)

                // 5. Left flower: three legs chained, no stops between them.
                .block("Left flower")
                .drive("Left flower", Mech.NONE, 2.0,
                        Leg.line(20, 108, 270),
                        Leg.lineFacing(20, 48, 270),
                        Leg.line(18, 48, 180))
                .pause("Left flower placement", FLOWER_PLACEMENT_SECONDS, Mech.PLACE)
                .pause("Left pollen pickup", POLLEN_PICKUP_SECONDS, Mech.INTAKE)

                // 6. Rear flower: turn 180 -> 90 over the first 2 in, then the open curve at heading 90.
                .block("Rear flower")
                .drive("Rear flower", Mech.NONE, 2.0,
                        Leg.line(20, 48, 90),
                        Leg.curveFacing(20, 126, 48, 126, 90))
                .pause("Rear flower placement", FLOWER_PLACEMENT_SECONDS, Mech.PLACE)
                .pause("Rear pollen pickup", POLLEN_PICKUP_SECONDS, Mech.INTAKE)

                // 7. Near Hive: one smooth arc out of the corner, then the long curve to the Hive.
                //    The corner arc ends at heading 269, not 270, so the ~180 degree turn has one
                //    definite direction (270 is exactly opposite 90 and could spin either way).
                .block("Near Hive")
                .drive("Near Hive", Mech.LAUNCH, 1.0,
                        Leg.curve(20, 126, 20, 112, 269),
                        Leg.curve(20, 14, 59.25, 18, 90))
                .pause("Near Hive shot", HIVE_SHOT_SECONDS, Mech.LAUNCH | Mech.FEED)

                // Parking is automatic (ParkPlanner): it always runs last, and picks its path from
                // where the robot actually is, so it also works after an early bail-out.
                .build();
    }

/**
 * Red or Blue. The whole route is written ONCE in red coordinates; blue is the same route rotated
 * 180 degrees about the field center: (x, y, heading) becomes (144 - x, 144 - y, heading + 180).
 *
 * Because that rotation undoes itself, the same methods also convert a real field position back
 * into the red frame.
 */
// -----------------------------------------------------------------------------
// ALLIANCE MIRRORING
// -----------------------------------------------------------------------------

public enum Alliance {
    RED(false, "Red"),
    BLUE(true, "Blue");

    public static final double FIELD_SIZE_INCHES = 144.0;

    private final boolean blue;
    private final String displayName;

    Alliance(boolean blue, String displayName) {
        this.blue = blue;
        this.displayName = displayName;
    }

    public String displayName() { return displayName; }

    public boolean isBlue() { return blue; }

    /** Red-frame x to real field x (or back). */
    public double x(double x) { return blue ? FIELD_SIZE_INCHES - x : x; }

    /** Red-frame y to real field y (or back). */
    public double y(double y) { return blue ? FIELD_SIZE_INCHES - y : y; }

    /** Red-frame heading to real field heading, in degrees [0, 360). */
    public double headingDeg(double redHeadingDeg) {
        double h = blue ? redHeadingDeg + 180.0 : redHeadingDeg;
        h %= 360.0;
        return h < 0.0 ? h + 360.0 : h;
    }
}

/**
 * A group of steps that are run together or skipped together (for example "drive to the Far Hive,
 * then shoot"). Before starting a block the time guard checks that the block AND the drive to the
 * park spot still fit in the auto; if not, the rest of the route is skipped and the robot parks.
 */
// -----------------------------------------------------------------------------
// ROUTE DATA: BLOCKS
// -----------------------------------------------------------------------------

public static final class Block {
    public final String name;
    public final List<Step> steps;
    /** Sum of the steps' planned durations. */
    public final double estimateSeconds;
    /** Where the robot is when the block finishes (red frame). */
    public final double endX, endY;

    Block(String name, List<Step> steps) {
        this.name = name;
        this.steps = Collections.unmodifiableList(steps);
        double total = 0.0;
        for (Step step : steps) total += step.estimateSeconds;
        this.estimateSeconds = total;
        Step last = steps.get(steps.size() - 1);
        this.endX = last.endX;
        this.endY = last.endY;
    }
}

/**
 * One straight or curved piece of a drive step, in RED field coordinates (inches, degrees).
 *
 * A leg starts wherever the previous leg ended. There are four kinds, named for what the robot's
 * nose does while it drives:
 * <ul>
 *   <li>{@link #line} / {@link #curve}: the heading turns steadily from the previous leg's heading
 *       to this leg's heading as the robot drives along it.</li>
 *   <li>{@link #lineFacing} / {@link #curveFacing}: the robot keeps ONE heading the whole way.</li>
 * </ul>
 * A curve has a single control point (a quadratic Bezier): the path leaves the start heading toward
 * the control point and arrives at the end coming from it.
 */
// -----------------------------------------------------------------------------
// ROUTE DATA: DRIVE LEGS
// -----------------------------------------------------------------------------

public static final class Leg {
    public final double x, y;                 // end point
    public final double controlX, controlY;   // curve control point (unused for lines)
    public final double headingDeg;           // heading at the end of the leg
    public final boolean curved;
    public final boolean holdHeading;         // true = keep headingDeg the whole leg

    private Leg(double x, double y, double controlX, double controlY, double headingDeg,
                boolean curved, boolean holdHeading) {
        this.x = x;
        this.y = y;
        this.controlX = controlX;
        this.controlY = controlY;
        this.headingDeg = headingDeg;
        this.curved = curved;
        this.holdHeading = holdHeading;
    }

    /** Straight line to (x, y), turning steadily to headingDeg on the way. */
    public static Leg line(double x, double y, double headingDeg) {
        return new Leg(x, y, 0.0, 0.0, headingDeg, false, false);
    }

    /** Straight line to (x, y) with the robot holding headingDeg the whole way. */
    public static Leg lineFacing(double x, double y, double headingDeg) {
        return new Leg(x, y, 0.0, 0.0, headingDeg, false, true);
    }

    /** Curve to (x, y) bending toward (controlX, controlY), turning steadily to headingDeg. */
    public static Leg curve(double controlX, double controlY, double x, double y, double headingDeg) {
        return new Leg(x, y, controlX, controlY, headingDeg, true, false);
    }

    /** Curve to (x, y) bending toward (controlX, controlY), holding headingDeg the whole way. */
    public static Leg curveFacing(double controlX, double controlY, double x, double y,
                                  double headingDeg) {
        return new Leg(x, y, controlX, controlY, headingDeg, true, true);
    }

    /** Length in inches of this leg when it starts at (startX, startY). */
    public double lengthFrom(double startX, double startY) {
        if (!curved) return Math.hypot(x - startX, y - startY);
        // Sample the quadratic Bezier; 24 pieces is accurate to well under an inch on this field.
        final int pieces = 24;
        double length = 0.0;
        double px = startX;
        double py = startY;
        for (int i = 1; i <= pieces; i++) {
            double t = i / (double) pieces;
            double u = 1.0 - t;
            double bx = u * u * startX + 2.0 * u * t * controlX + t * t * x;
            double by = u * u * startY + 2.0 * u * t * controlY + t * t * y;
            length += Math.hypot(bx - px, by - py);
            px = bx;
            py = by;
        }
        return length;
    }
}

/**
 * What the mechanisms should be doing during a step. Combine flags with {@code |},
 * e.g. {@code LAUNCH | FEED} = spin the launcher and feed it.
 */
// -----------------------------------------------------------------------------
// ROUTE DATA: MECHANISM FLAGS
// -----------------------------------------------------------------------------

public static final class Mech {
    private Mech() { }

    public static final int NONE = 0;
    /** Intake rollers on. */
    public static final int INTAKE = 1;
    /** Launcher pair spinning at the distance-based shot RPM. */
    public static final int LAUNCH = 2;
    /** Feed rollers on once the launcher has had time to spin up. */
    public static final int FEED = 4;
    /** Flower placement (see RobotConfig.AUTO_PLACEMENT_INTAKE_POWER). */
    public static final int PLACE = 8;
}

/**
 * Picks the drive to the park spot (the Human Player Loading Zone) from wherever the robot is, so
 * it never cuts diagonally across the field. It reuses the corner curves and the x = 20 lane the
 * rest of the route already drives. Works in RED coordinates; the caller converts for blue.
 */
// -----------------------------------------------------------------------------
// AUTOMATIC PARKING
// -----------------------------------------------------------------------------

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
 * A complete autonomous plan: a start pose and an ordered list of {@link Block}s, all in RED
 * coordinates. Build one with {@link #builder}; see {@link BioBuzzRoute} for the real route.
 * Parking is not part of the list: the runner always parks last (or early, if time runs short).
 */
// -----------------------------------------------------------------------------
// ROUTE BUILDER
// -----------------------------------------------------------------------------

public static final class Route {
    public final double startX, startY, startHeadingDeg;
    public final List<Block> blocks;

    private Route(double startX, double startY, double startHeadingDeg, List<Block> blocks) {
        this.startX = startX;
        this.startY = startY;
        this.startHeadingDeg = startHeadingDeg;
        this.blocks = Collections.unmodifiableList(blocks);
    }

    public static Builder builder(double startX, double startY, double startHeadingDeg) {
        return new Builder(startX, startY, startHeadingDeg);
    }

    /** Every point the robot is meant to pass through, as {x, y, headingDeg} (for the field view). */
    public List<double[]> waypoints() {
        List<double[]> points = new ArrayList<>();
        points.add(new double[] {startX, startY, startHeadingDeg});
        for (Block block : blocks) {
            for (Step step : block.steps) {
                for (Leg leg : step.legs) {
                    points.add(new double[] {leg.x, leg.y, leg.headingDeg});
                }
            }
        }
        return points;
    }

    /** Fluent builder that tracks where the robot is, so each step knows where it starts. */
    public static final class Builder {
        private final double startX, startY, startHeadingDeg;
        private final List<Block> blocks = new ArrayList<>();
        private String blockName;
        private List<Step> blockSteps;
        private double x, y, headingDeg;

        private Builder(double startX, double startY, double startHeadingDeg) {
            this.startX = startX;
            this.startY = startY;
            this.startHeadingDeg = startHeadingDeg;
            this.x = startX;
            this.y = startY;
            this.headingDeg = startHeadingDeg;
        }

        /** Starts a new block; the steps added next belong to it. */
        public Builder block(String name) {
            closeBlock();
            blockName = name;
            blockSteps = new ArrayList<>();
            return this;
        }

        /** Drive along {@code legs} in order, as one smooth path with no stops between legs. */
        public Builder drive(String name, int mech, double handoffInches, Leg... legs) {
            requireBlock();
            if (legs.length == 0) throw new IllegalArgumentException(name + ": a drive needs a leg");
            List<Leg> list = new ArrayList<>();
            Collections.addAll(list, legs);
            double inches = RouteTiming.length(x, y, list);
            double seconds = RouteTiming.driveSeconds(inches, RouteTiming.BLOCK_SAFETY);
            Leg last = list.get(list.size() - 1);
            blockSteps.add(new Step(name, mech, list, 0.0, handoffInches,
                    x, y, headingDeg, last.x, last.y, last.headingDeg, seconds));
            x = last.x;
            y = last.y;
            headingDeg = last.headingDeg;
            return this;
        }

        /** Stay where we are for {@code seconds} with the given mechanisms running. */
        public Builder pause(String name, double seconds, int mech) {
            requireBlock();
            blockSteps.add(new Step(name, mech, Collections.<Leg>emptyList(), seconds, 0.0,
                    x, y, headingDeg, x, y, headingDeg, seconds));
            return this;
        }

        public Route build() {
            closeBlock();
            if (blocks.isEmpty()) throw new IllegalStateException("A route needs at least one block");
            return new Route(startX, startY, startHeadingDeg, new ArrayList<>(blocks));
        }

        private void requireBlock() {
            if (blockSteps == null) throw new IllegalStateException("Call block(name) first");
        }

        private void closeBlock() {
            if (blockSteps != null && !blockSteps.isEmpty()) {
                blocks.add(new Block(blockName, blockSteps));
            }
            blockSteps = null;
        }
    }
}

/**
 * Rough drive-time model used ONLY by the time guard (deciding whether another block fits before
 * the auto ends). It does not drive the robot. It assumes a trapezoid speed profile using the same
 * speed limits the follower gets (RobotConfig.AUTO_MAX_*), plus a short settle at the end.
 */
// -----------------------------------------------------------------------------
// DRIVE TIME ESTIMATES
// -----------------------------------------------------------------------------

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
 * One thing the robot does: either DRIVE along a chain of legs, or WAIT in place for a time.
 * Steps are immutable and are created by {@link Route.Builder}, which also fills in where each one
 * starts and ends and roughly how long it takes.
 */
// -----------------------------------------------------------------------------
// ROUTE DATA: STEPS
// -----------------------------------------------------------------------------

public static final class Step {
    public final String name;
    /** Mechanism flags from {@link Mech} that are active for the whole step. */
    public final int mech;
    /** DRIVE steps only; empty for waits. */
    public final List<Leg> legs;
    /** WAIT steps only. */
    public final double waitSeconds;
    /**
     * DRIVE steps: how close (inches) to the final point the robot must get before the NEXT step may
     * start. 0 = wait until the path has completely finished and the robot has settled.
     */
    public final double handoffInches;

    // Planned start and end of the step, red frame. Used for the time guard and the dashboard.
    public final double startX, startY, startHeadingDeg;
    public final double endX, endY, endHeadingDeg;
    /** Planned duration in seconds (drive time model, or the wait). */
    public final double estimateSeconds;

    Step(String name, int mech, List<Leg> legs, double waitSeconds, double handoffInches,
         double startX, double startY, double startHeadingDeg,
         double endX, double endY, double endHeadingDeg, double estimateSeconds) {
        this.name = name;
        this.mech = mech;
        this.legs = Collections.unmodifiableList(legs);
        this.waitSeconds = waitSeconds;
        this.handoffInches = handoffInches;
        this.startX = startX;
        this.startY = startY;
        this.startHeadingDeg = startHeadingDeg;
        this.endX = endX;
        this.endY = endY;
        this.endHeadingDeg = endHeadingDeg;
        this.estimateSeconds = estimateSeconds;
    }

    public boolean isDrive() { return !legs.isEmpty(); }
}

/**
 * Decides, from the clock, whether there is still time for another block or whether the robot
 * must go park NOW. All positions are RED coordinates. Pure math, no robot objects.
 */
// -----------------------------------------------------------------------------
// AUTO TIME GUARD
// -----------------------------------------------------------------------------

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
