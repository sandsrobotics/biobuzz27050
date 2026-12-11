package org.firstinspires.ftc.teamcode.opmodes.auto.route;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * A complete autonomous plan: a start pose and an ordered list of {@link Block}s, all in RED
 * coordinates. Build one with {@link #builder}; see {@link BioBuzzRoute} for the real route.
 * Parking is not part of the list: the runner always parks last (or early, if time runs short).
 */
public final class Route {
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
