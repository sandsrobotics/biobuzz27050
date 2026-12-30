package org.firstinspires.ftc.teamcode.opmodes.auto;

import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.FlowerArmConfig;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * THE WAYS AROUND THE FIELD, as plain data (RED coordinates; blue is the same route rotated 180 degrees).
 * Every path starts from wherever the robot is, so MatchAuto and VKTelOp can go from any job to any other.
 * They keep clear of the HIVE, the FLOWERS and the walls. The way to the other end of the field is the lane beside the HIVE.
 *
 * WHAT to do next is decided in MatchAuto. Positions: config/FieldConfig. Times and speeds: config/AutoConfig.
 * No FTC imports, so it can be tested on a laptop. MovePaths turns a Move into a Pedro path.
 */
public final class MatchRoute {
    private MatchRoute() { }

    /** The places with 4 balls waiting. */
    public enum Pickup { GARDEN, REAR_FLOWER, SIDE_FLOWER }

    private static final double[] LANE_FACING_WALL = {FieldConfig.LANE_X, FieldConfig.LANE_Y, 180};
    private static final double[] LANE_FACING_REAR = {FieldConfig.LANE_X, FieldConfig.LANE_Y, 90};
    /** Off the far wall and past the rear FLOWER, hardly turned yet: a turning corner would cross the centre line (G402). */
    private static final double[] FAR_WALL_CLEAR = {54, 114, 245};

    // =================================================================== shooting spots
    /** To the shot at the near / far cell. */
    public static List<Move> toShot(double[] from, boolean far) {
        if (far) {
            if (from[0] < 20 && from[1] < 20)     // straight out of the GARDEN, between the side FLOWER and the HIVE
                return path(Move.curve("garden to far spot", from, FieldConfig.FAR_SPOT, 0.65, 39.7, 73.6, 14.4, 102.7));
            if (from[1] < 80) return path(toLane(from, LANE_FACING_WALL),
                    Move.curve("lane to far spot", LANE_FACING_WALL, FieldConfig.FAR_SPOT, 0.8, 22, 112));
            if (from[1] < 105 && from[0] < 45)    // beside the HIVE: round its corner
                return path(Move.curve("to far spot", from, FieldConfig.FAR_SPOT, 0.8, Math.min(from[0], 28), 114));
            boolean facingRear = Math.abs(turn(from[2], FieldConfig.FAR_RETURN[2])) < Math.abs(turn(from[2], FieldConfig.FAR_SPOT[2]));
            return path(Move.line("back to far spot", from, facingRear ? FieldConfig.FAR_RETURN : FieldConfig.FAR_SPOT, 1.0));
        }
        if (from[1] > 60) {
            double[] lane = Math.abs(turn(from[2], 90)) < 90 ? LANE_FACING_REAR : LANE_FACING_WALL;
            return path(toLane(from, lane), Move.line("lane to near spot", lane, FieldConfig.NEAR_SPOT, 1.0));
        }
        return path(Move.curve("to near spot", from, FieldConfig.NEAR_SPOT, 1.0, 27, 27));
    }

    /** VKTelOp: straight in front of the cell that is up, from anywhere. */
    public static List<Move> toFront(double[] from, boolean far) {
        double[] to = far ? FieldConfig.FRONT_FAR : FieldConfig.FRONT_NEAR;
        double fromWall = far ? FieldConfig.FIELD_IN - from[1] : from[1];
        boolean close = Math.hypot(from[0] - to[0], from[1] - to[1]) < 20 && Math.abs(turn(from[2], to[2])) < 20;
        if (close) return path(Move.line("front of the cell", from, to, 1.0));
        if (fromWall < 38) return path(Move.curve("front of the cell", from, to, 0.6, to[0], offWall(far, 32)));   // already on that side
        List<Move> r = new ArrayList<>();
        boolean ownSide = from[0] < FieldConfig.CENTER + 25;
        double[] at = from;
        if (fromWall > 100) {                                  // other end of the field: round the HIVE first
            at = ownSide ? LANE_FACING_WALL : new double[] {FieldConfig.FIELD_IN - FieldConfig.LANE_X, FieldConfig.LANE_Y, 0};
            r.add(toLane(from, at));
        }
        r.add(ownSide ? Move.curve("front of the cell", at, to, 0.8, 17, offWall(far, 20), to[0], offWall(far, 30))
                : Move.curve("front of the cell", at, to, 0.8, 132, offWall(far, 12), to[0], offWall(far, 22)));
        return r;
    }

    /** VKTelOp: to the spot beside the HIVE. From either end of the field it swings wide of the corner. */
    public static List<Move> toShootingSpot(double[] from, double[] spot) {
        if (from[1] < 40) return path(Move.curve("shooting spot", from, spot, 1.0, spot[0], 20));
        if (from[1] > FieldConfig.FIELD_IN - 40) return path(Move.curve("shooting spot", from, spot, 1.0, from[0], 112, spot[0], 118));   // off the wall first: the rear FLOWER is beside it
        return path(Move.line("shooting spot", from, spot, 1.0));
    }

    // =================================================================== picking up 4 balls
    /** Drive there and collect. flowerSeconds = how long to sit at a FLOWER. */
    public static List<Step> pickup(Pickup what, double[] from, double flowerSeconds) {
        if (what != Pickup.GARDEN) {
            boolean rear = what == Pickup.REAR_FLOWER;
            double[] lineup = rear ? FieldConfig.FLOWER_LINEUP : FieldConfig.SIDE_LINEUP, in = rear ? FieldConfig.FLOWER_IN : FieldConfig.SIDE_IN;
            String name = rear ? "rear flower" : "side flower";
            return Arrays.asList(
                    Step.drive("to " + name, rear ? toRearFlower(from) : toSideFlower(from), 0, false),   // arm still UP while turning: it would sweep the wall
                    Step.dwell("lower flower arm", FlowerArmConfig.MOVE_SECONDS, 0, true),
                    Step.drive("into " + name, path(Move.line("into " + name, lineup, in, 1.0)), AutoConfig.INTAKE_POWER, true),
                    Step.dwell(name, flowerSeconds, AutoConfig.INTAKE_POWER, true),
                    // Back clear of the wall while the arm still holds the flower, then stow it.
                    Step.drive("back away from " + name, path(Move.line("back away from " + name, in, lineup, 1.0)), AutoConfig.INTAKE_POWER, true),
                    raiseArm());
        }
        return Arrays.asList(
                Step.drive("to garden", toGarden(from), 0, false),
                Step.drive("into garden", path(Move.line("into garden", FieldConfig.GARDEN_LINEUP, FieldConfig.GARDEN_IN, 1.0)), AutoConfig.INTAKE_POWER, false),
                Step.dwell("garden", AutoConfig.GARDEN_DWELL_SECONDS, AutoConfig.INTAKE_POWER, false));
    }

    static Step raiseArm() { return Step.dwell("raise flower arm", FlowerArmConfig.MOVE_SECONDS, 0, false); }

    /** Where the robot stands after a pickup. */
    public static double[] endOf(Pickup what) {
        return what == Pickup.GARDEN ? FieldConfig.GARDEN_IN : what == Pickup.REAR_FLOWER ? FieldConfig.FLOWER_IN : FieldConfig.SIDE_IN;
    }

    private static List<Move> toGarden(double[] from) {
        if (from[1] > 45) return path(toLane(from, LANE_FACING_WALL), Move.line("lane to garden", LANE_FACING_WALL, FieldConfig.GARDEN_LINEUP, 1.0));
        List<Move> r = new ArrayList<>();
        double[] at = from;
        if (from[1] < FieldConfig.START_CLEAR[1] - 1) {        // touching the wall: straight off it before turning
            at = new double[] {from[0], FieldConfig.START_CLEAR[1], from[2]};
            r.add(Move.line("move forward clear of wall", from, at, 1.0));
        }
        r.add(Move.curve("to garden", at, FieldConfig.GARDEN_LINEUP, 0.8, 51, 26, 40, 10));
        return r;
    }

    private static List<Move> toRearFlower(double[] from) {
        if (from[1] <= 80) return path(toLane(from, LANE_FACING_REAR), Move.curve("lane to rear flower", LANE_FACING_REAR, FieldConfig.FLOWER_LINEUP, 1.0, 24, 110));
        List<Move> r = new ArrayList<>();
        double[] at = from;
        if (from[1] > 125) {
            at = FAR_WALL_CLEAR;
            r.add(Move.curve("clear of the far wall", from, at, 1.0, from[0], 122));
        }
        r.add(Move.curve("curve to face rear flower", at, FieldConfig.FLOWER_LINEUP, 0.9, 36, 120, 38, 110));
        return r;
    }

    private static List<Move> toSideFlower(double[] from) {
        if (from[1] > 60) return path(toLane(from, LANE_FACING_WALL), Move.line("lane to side flower", LANE_FACING_WALL, FieldConfig.SIDE_LINEUP, 1.0));
        return path(Move.curve("to side flower", from, FieldConfig.SIDE_LINEUP, 0.9, 27, 36));
    }

    // =================================================================== parking
    /** The auto's and both TeleOps' park, from anywhere on our side. */
    public static List<Move> toPark(double[] from) {
        double[] to = FieldConfig.AUTO_PARK;
        if (from[1] < 60) return path(Move.curve("parking", from, to, 1.0, 24, 55, 18, 80));
        if (from[1] <= 100) return path(Move.curve("parking", from, to, 1.0, 18, 92));
        if (from[1] > 126 && from[0] > 40) return path(Move.curve("parking", from, to, 1.0, from[0], 106, 30, 112));   // off the far wall first
        return path(Move.curve("parking", from, to, 0.5, 13, 121));   // turns early, then slides in along the wall
    }

    // =================================================================== helpers
    /** From either end of the field into the lane beside the HIVE, without stopping there. */
    private static Move toLane(double[] from, double[] lane) {
        double x = lane[0];
        if (from[1] > 125) return Move.curve("to the lane", from, lane, 1.0, from[0], 112, x, 118).passThrough();   // off the far wall first
        if (from[1] > 80) return Move.curve("to the lane", from, lane, 1.0, x, 114).passThrough();
        if (from[1] < 20) return Move.curve("to the lane", from, lane, 1.0, x, 20).passThrough();
        return Move.curve("to the lane", from, lane, 1.0, x, Math.min(from[1] + 10, lane[1])).passThrough();
    }

    private static double offWall(boolean far, double inches) { return far ? FieldConfig.FIELD_IN - inches : inches; }
    private static double turn(double from, double to) { return ((to - from) % 360.0 + 540.0) % 360.0 - 180.0; }
    private static List<Move> path(Move... moves) { return Arrays.asList(moves); }

    /** Rough seconds for a drive, for planning. */
    public static double seconds(List<Move> moves) {
        double t = AutoConfig.DRIVE_OVERHEAD_SECONDS;
        for (Move m : moves) t += m.length() / AutoConfig.AVERAGE_SPEED;
        return t;
    }

    public static double secondsFor(List<Step> steps) {
        double t = 0;
        for (Step s : steps) t += s.kind == Step.Kind.DRIVE ? seconds(s.path) : s.seconds;
        return t;
    }

    // =========================================================================================
    // The two small data types used above.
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
        public final boolean passThrough; // don't stop at the end: the next move takes over before it

        private Move(String name, double[] from, double[] to, double headingDoneAt, double[] controls, boolean passThrough) {
            this.name = name;
            this.from = from;
            this.to = to;
            this.headingDoneAt = headingDoneAt;
            this.controls = controls;
            this.passThrough = passThrough;
        }

        Move passThrough() { return new Move(name, from, to, headingDoneAt, controls, true); }
        /** The same move, starting where the robot really is. */
        Move startingAt(double[] pose) { return new Move(name, pose, to, headingDoneAt, controls, passThrough); }

        public static Move line(String name, double[] from, double[] to, double headingDoneAt) {
            return new Move(name, from, to, headingDoneAt, new double[0], false);
        }

        public static Move curve(String name, double[] from, double[] to, double headingDoneAt,
                                 double... controls) {
            return new Move(name, from, to, headingDoneAt, controls, false);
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
            return from[2] + turn(from[2], to[2]) * f;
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

    /** One thing to do. MatchAuto plays them in order. */
    public static final class Step {
        public enum Kind { SHOOT, DRIVE, DWELL, WAIT_FOR_TIP }

        public final Kind kind;
        public final String label;
        public final List<Move> path;    // DRIVE only
        public final double seconds;     // DWELL and WAIT_FOR_TIP
        public final double intake;      // intake power while this step runs
        public final boolean flowerArmDown;

        private Step(Kind kind, String label, List<Move> path, double seconds, double intake, boolean flowerArmDown) {
            this.kind = kind;
            this.label = label;
            this.path = path;
            this.seconds = seconds;
            this.intake = intake;
            this.flowerArmDown = flowerArmDown;
        }

        public static Step shoot(String label) { return new Step(Kind.SHOOT, label, Collections.emptyList(), 0, 0, false); }
        public static Step drive(String label, List<Move> path, double intake, boolean flowerArmDown) { return new Step(Kind.DRIVE, label, path, 0, intake, flowerArmDown); }
        public static Step dwell(String label, double seconds, double intake, boolean flowerArmDown) { return new Step(Kind.DWELL, label, Collections.emptyList(), seconds, intake, flowerArmDown); }
        public static Step waitForTip(double seconds) { return new Step(Kind.WAIT_FOR_TIP, "waiting for our partner's tip", Collections.emptyList(), seconds, 0, false); }
    }
}
