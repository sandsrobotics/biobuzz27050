package org.firstinspires.ftc.teamcode.opmodes.auto.route;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.RoutePlanning.RouteTiming;

/** Route-only data types: alliance, drive legs, steps, blocks, and the route builder. */
public final class RouteModel {
    private RouteModel() { }

/**
 * Red or Blue. The whole route is written ONCE in red coordinates; blue is the same route rotated
 * 180 degrees about the field center: (x, y, heading) becomes (144 - x, 144 - y, heading + 180).
 *
 * Because that rotation undoes itself, the same methods also convert a real field position back
 * into the red frame.
 */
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
 * A complete autonomous plan: a start pose and an ordered list of {@link Block}s, all in RED
 * coordinates. Build one with {@link #builder}; see {@link BioBuzzRoute} for the real route.
 * Parking is not part of the list: the runner always parks last (or early, if time runs short).
 */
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
 * One thing the robot does: either DRIVE along a chain of legs, or WAIT in place for a time.
 * Steps are immutable and are created by {@link Route.Builder}, which also fills in where each one
 * starts and ends and roughly how long it takes.
 */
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
}
