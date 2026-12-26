package org.firstinspires.ftc.teamcode.opmodes.auto;

import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.FlowerArmConfig;

import java.util.ArrayList;
import java.util.List;

/**
 * THE AUTO ROUTE, as plain data (RED coordinates; blue is the same route rotated 180 degrees).
 *
 *   1. shoot the 4 preloads from START, facing the near HIVE             -> tip 1
 *   2. move forward clear of the wall, turn to 180 degrees, then drive toward the GARDEN
 *   3. one curve to the far spot, shoot the far cell
 *   4. into the rear FLOWER, grab 4, back off, shoot the far cell        -> tip 2
 *   5. park in the LOADING ZONE (the optional side FLOWER pass is disabled in the current config).
 *
 * Positions: config/FieldConfig. Times and speeds: config/AutoConfig.
 * KEEP THE LINE FORMAT (one Move per line, one r.add(Step...) per line): tools/*.py read this file.
 * This file has no FTC imports, so it can be tested on a laptop. MovePaths turns a Move into a Pedro path.
 */
public final class MatchRoute {
    private MatchRoute() { }

    // ---- moves: Move.line(name, from, to, headingDoneAt) / Move.curve(name, from, to, headingDoneAt, controls...)
    public static final Move CLEAR_WALL = Move.line("move forward clear of wall", FieldConfig.START, FieldConfig.START_CLEAR, 1.0);
    public static final Move TO_GARDEN = Move.curve("to garden", FieldConfig.START_GARDEN, FieldConfig.GARDEN_LINEUP, 1.0,
            54.8986, 28.923, 31.7302, 19.048);
    public static final Move INTO_GARDEN = Move.line("into garden", FieldConfig.GARDEN_LINEUP, FieldConfig.GARDEN_IN, 1.0);
    public static final Move GARDEN_TO_FAR = Move.curve("garden to far spot", FieldConfig.GARDEN_IN, FieldConfig.FAR_SPOT, 1.0, 34, 30, 16, 100);
    public static final Move INTO_FLOWER = Move.line("into rear flower", FieldConfig.FAR_SPOT, FieldConfig.FLOWER_IN, 0.6);
    public static final Move FLOWER_TO_FAR = Move.line("back to far spot", FieldConfig.FLOWER_IN, FieldConfig.FAR_RETURN, 1.0);
    public static final Move TO_SWEEP = Move.line("line up sweep", FieldConfig.FAR_SPOT, FieldConfig.SWEEP_LINEUP, 1.0);
    public static final Move SWEEP = Move.curve("sweeping", FieldConfig.SWEEP_LINEUP, FieldConfig.SWEEP_END, 1.0, 30, 132);
    public static final Move SWEEP_TO_FAR = Move.curve("sweep to far spot", FieldConfig.SWEEP_END, FieldConfig.FAR_SPOT, 1.0, 30, 122);
    public static final Move SWEEP_TO_NEAR = Move.curve("sweep to near spot", FieldConfig.SWEEP_END, FieldConfig.NEAR_SPOT, 1.0, 34, 120, 30, 50);
    public static final Move FAR_TO_SIDE = Move.curve("far spot to side flower", FieldConfig.FAR_SPOT, FieldConfig.SIDE_LINEUP, 1.0, 24, 100, 32, 52);
    public static final Move INTO_SIDE = Move.line("into side flower", FieldConfig.SIDE_LINEUP, FieldConfig.SIDE_IN, 1.0);
    public static final Move SIDE_TO_FAR = Move.curve("side flower to far spot", FieldConfig.SIDE_IN, FieldConfig.FAR_SPOT, 1.0, 32, 52, 24, 100);
    public static final Move SIDE_TO_NEAR = Move.line("side flower to near spot", FieldConfig.SIDE_IN, FieldConfig.NEAR_SPOT, 1.0);

    static final double I = AutoConfig.INTAKE_POWER;

    /** The route that always runs. Cell flag: false = audience (near) CELL, true = rear (far) CELL. */
    public static List<Step> baseRoute() {
        List<Step> r = new ArrayList<>();
        r.add(Step.shoot("preload", false));
        r.add(Step.drive(CLEAR_WALL, 0, false, 0));
        r.add(Step.turn("turn left to face garden (heading 180)", FieldConfig.START_GARDEN_HEADING, true));
        r.add(Step.drive(TO_GARDEN, 0, true, 8));
        r.add(Step.drive(INTO_GARDEN, I, true, 0));
        r.add(Step.dwell("garden", AutoConfig.GARDEN_DWELL_SECONDS, I, true));
        r.add(Step.drive(GARDEN_TO_FAR, 0, true, 0));
        r.add(Step.shoot("garden load", true));
        r.add(Step.dwell("lower flower arm", FlowerArmConfig.MOVE_SECONDS, 0, true, true));
        r.add(Step.drive(INTO_FLOWER, I, true, 0, true));
        r.add(Step.dwell("flower", AutoConfig.FLOWER_DWELL_SECONDS, I, true, true));
        r.add(Step.dwell("raise flower arm", FlowerArmConfig.MOVE_SECONDS, 0, true));
        r.add(Step.drive(FLOWER_TO_FAR, 0, true, 0));
        r.add(Step.shoot("flower load", true));
        return r;
    }

    /**
     * Partner-preload sweep (only if AutoConfig.PARTNER_SWEEP). Starts at the far spot.
     * farUp = the far cell is the one that is up now; otherwise the near cell is.
     */
    public static List<Step> partnerRoute(boolean farUp) {
        List<Step> r = new ArrayList<>();
        r.add(Step.drive(TO_SWEEP, 0, true, 0));
        r.add(Step.drive(SWEEP, I, true, 0));
        if (farUp) {
            r.add(Step.drive(SWEEP_TO_FAR, I, true, 0));
            r.add(Step.shoot("partner balls (far cell)", true));
        } else {
            r.add(Step.drive(SWEEP_TO_NEAR, I, false, 0));
            r.add(Step.shoot("partner balls (near cell)", false));
        }
        return r;
    }

    /**
     * Side FLOWER (only if there is time). Starts at the far spot, shoots whichever cell is up.
     * After tip 2 that is normally the audience (near) cell, because every tip swaps the cells.
     */
    public static List<Step> sideRoute(boolean farUp) {
        List<Step> r = new ArrayList<>();
        r.add(Step.drive(FAR_TO_SIDE, 0, farUp, 0));
        r.add(Step.dwell("lower flower arm", FlowerArmConfig.MOVE_SECONDS, 0, farUp, true));
        r.add(Step.drive(INTO_SIDE, I, farUp, 0, true));
        r.add(Step.dwell("side flower", AutoConfig.FLOWER_DWELL_SECONDS, I, farUp, true));
        r.add(Step.dwell("raise flower arm", FlowerArmConfig.MOVE_SECONDS, 0, farUp));
        if (farUp) {
            r.add(Step.drive(SIDE_TO_FAR, 0, true, 0));
            r.add(Step.shoot("side flower load (far cell)", true));
        } else {
            r.add(Step.drive(SIDE_TO_NEAR, 0, false, 0));
            r.add(Step.shoot("side flower load (near cell)", false));
        }
        return r;
    }

    /** Every move, for tests and the visualizer. */
    public static List<Move> allMoves() {
        List<Move> all = new ArrayList<>();
        for (Step s : baseRoute()) if (s.move != null) all.add(s.move);
        for (Step s : partnerRoute(true)) if (s.move != null) all.add(s.move);
        for (Step s : partnerRoute(false)) if (s.move != null) all.add(s.move);
        for (Step s : sideRoute(true)) if (s.move != null) all.add(s.move);
        for (Step s : sideRoute(false)) if (s.move != null) all.add(s.move);
        return all;
    }

    /** Park from wherever the robot is: a curve into the LOADING ZONE ending at FieldConfig.PARK. */
    public static Move park(double[] from) {
        if (from[1] >= 60 && from[1] <= 90) return Move.curve("parking", from, FieldConfig.PARK, 1.0, 18, 92);
        boolean low = from[1] < 80;
        return low
                ? Move.curve("parking", from, FieldConfig.PARK, 1.0, 24, 55, 18, 80)
                : Move.curve("parking", from, FieldConfig.PARK, 1.0, 30, 112);
    }

    // =========================================================================================
    // The two small data types the route is made of.
    // =========================================================================================

    /**
     * One smooth move of the robot centre, in RED coordinates. A Bezier curve (a line is a curve
     * with no control points) plus a heading that turns linearly from the start heading to the end
     * heading and is finished at fraction {@code headingDoneAt} of the path.
     * No FTC imports: laptop tests sample this directly, and MovePaths turns it into a Pedro path.
     */
    public static final class Move {
        public final String name;
        public final double[] from;      // {x, y, headingDeg}
        public final double[] to;
        public final double headingDoneAt;
        public final double[] controls;  // x0, y0, x1, y1 ...

        private Move(String name, double[] from, double[] to, double headingDoneAt, double[] controls) {
            this.name = name;
            this.from = from;
            this.to = to;
            this.headingDoneAt = headingDoneAt;
            this.controls = controls;
        }

        public static Move line(String name, double[] from, double[] to, double headingDoneAt) {
            return new Move(name, from, to, headingDoneAt, new double[0]);
        }

        public static Move curve(String name, double[] from, double[] to, double headingDoneAt,
                                 double... controls) {
            return new Move(name, from, to, headingDoneAt, controls);
        }

        /** Point on the path, t from 0 to 1 (de Casteljau). */
        public double[] pointAt(double t) {
            int n = controls.length / 2 + 2;
            double[] xs = new double[n], ys = new double[n];
            xs[0] = from[0]; ys[0] = from[1];
            for (int i = 0; i < controls.length / 2; i++) { xs[i + 1] = controls[2 * i]; ys[i + 1] = controls[2 * i + 1]; }
            xs[n - 1] = to[0]; ys[n - 1] = to[1];
            for (int level = n - 1; level > 0; level--) {
                for (int i = 0; i < level; i++) {
                    xs[i] = xs[i] + (xs[i + 1] - xs[i]) * t;
                    ys[i] = ys[i] + (ys[i + 1] - ys[i]) * t;
                }
            }
            return new double[] {xs[0], ys[0]};
        }

        /** Heading in degrees at t. Turns the SHORT way (an exact 180 turn is ambiguous: avoid it). */
        public double headingAt(double t) {
            double f = headingDoneAt <= 0 ? 1.0 : Math.min(1.0, t / headingDoneAt);
            double diff = ((to[2] - from[2]) % 360.0 + 540.0) % 360.0 - 180.0;
            return from[2] + diff * f;
        }

        /** Turn amount in degrees, signed (positive = counter-clockwise). */
        public double turnDegrees() {
            return ((to[2] - from[2]) % 360.0 + 540.0) % 360.0 - 180.0;
        }

        public double length() {
            double sum = 0;
            double[] last = pointAt(0);
            for (int i = 1; i <= 200; i++) {
                double[] p = pointAt(i / 200.0);
                sum += Math.hypot(p[0] - last[0], p[1] - last[1]);
                last = p;
            }
            return sum;
        }
    }

    /** One line of the route. Plain data so the estimator, the tests and the visualizer can read it. */
    public static final class Step {
        public enum Kind { SHOOT, DRIVE, DWELL, TURN }

        public final Kind kind;
        public final String label;
        public final Move move;          // DRIVE only
        public final double seconds;     // DWELL only
        public final double intake;      // intake power while this step runs
        public final boolean farCell;    // which CELL the chassis faces
        public final double blendIn;     // DRIVE only: start the next step this far before the end
        public final boolean flowerArmDown;
        public final double headingDegrees; // TURN only, red-frame heading

        private Step(Kind kind, String label, Move move, double seconds, double intake, boolean farCell,
                     double blendIn, boolean flowerArmDown, double headingDegrees) {
            this.kind = kind;
            this.label = label;
            this.move = move;
            this.seconds = seconds;
            this.intake = intake;
            this.farCell = farCell;
            this.blendIn = blendIn;
            this.flowerArmDown = flowerArmDown;
            this.headingDegrees = headingDegrees;
        }

        public static Step shoot(String label, boolean farCell) {
            return new Step(Kind.SHOOT, label, null, 0, 0, farCell, 0, false, 0);
        }

        public static Step turn(String label, double headingDegrees, boolean farCell) {
            return new Step(Kind.TURN, label, null, 0, 0, farCell, 0, false, headingDegrees);
        }

        public static Step drive(Move move, double intake, boolean farCell, double blendIn) {
            return drive(move, intake, farCell, blendIn, false);
        }

        public static Step drive(Move move, double intake, boolean farCell, double blendIn,
                                 boolean flowerArmDown) {
            return new Step(Kind.DRIVE, move.name, move, 0, intake, farCell, blendIn, flowerArmDown, 0);
        }

        public static Step dwell(String label, double seconds, double intake, boolean farCell) {
            return dwell(label, seconds, intake, farCell, false);
        }

        public static Step dwell(String label, double seconds, double intake, boolean farCell,
                                 boolean flowerArmDown) {
            return new Step(Kind.DWELL, label, null, seconds, intake, farCell, 0, flowerArmDown, 0);
        }
    }
}
