package org.firstinspires.ftc.teamcode.opmodes.auto;

import org.firstinspires.ftc.teamcode.config.FieldConfig;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * THE ROUTES, as plain data (RED coordinates; blue is the same route rotated 180 degrees).
 * The ORDER of the auto is in MatchAuto. Positions: config/FieldConfig. MovePaths turns a Move into a Pedro path.
 */
public final class MatchRoute {
    private MatchRoute() { }

    private static final double[] LANE_FACING_WALL = {FieldConfig.LANE_X, FieldConfig.LANE_Y, 180};
    /** Off the far wall and past the rear FLOWER, hardly turned yet: a turning corner would cross the centre line (G402). */
    private static final double[] FAR_WALL_CLEAR = {54, 114, 245};
    /** What the turret comfortably reaches from the shooting spot, degrees left / right of straight ahead. */
    private static final double REACH_LEFT_DEG = 50, REACH_RIGHT_DEG = 75;

    // =================================================================== the auto's routes
    public static final List<Move> TO_GARDEN = path(
            Move.line("move forward clear of wall", FieldConfig.START, FieldConfig.START_CLEAR, 1.0),
            Move.curve("to garden", FieldConfig.START_CLEAR, FieldConfig.GARDEN_LINEUP, 0.8, 51, 26, 40, 10));
    public static final List<Move> INTO_GARDEN = path(
            Move.line("along the garden wall", FieldConfig.GARDEN_LINEUP, FieldConfig.GARDEN_AT_BALLS, 1.0),
            Move.line("into garden", FieldConfig.GARDEN_AT_BALLS, FieldConfig.GARDEN_IN, 0.8));
    public static final List<Move> GARDEN_TO_FAR_CELL = path(
            Move.curve("to the far cell", FieldConfig.GARDEN_IN, FieldConfig.FAR_SPOT, 0.65, 39.7, 73.6, 14.4, 102.7));

    /** From the far wall to the rear FLOWER, facing it. The arm must still be UP: it would sweep the wall. */
    public static List<Move> toFlower(double[] from) {
        return path(Move.curve("clear of the far wall", from, FAR_WALL_CLEAR, 1.0, from[0], 122).passThrough(),
                Move.curve("to rear flower", FAR_WALL_CLEAR, FieldConfig.FLOWER_LINEUP, 0.9, 36, 120, 38, 110));
    }
    public static final List<Move> INTO_FLOWER = path(Move.line("into rear flower", FieldConfig.FLOWER_LINEUP, FieldConfig.FLOWER_IN, 1.0));
    public static final List<Move> NUDGE_IN_FLOWER = path(Move.line("nudge left in the flower", FieldConfig.FLOWER_IN, FieldConfig.FLOWER_NUDGE, 1.0));
    public static final List<Move> OUT_OF_FLOWER = path(Move.line("back away from rear flower", FieldConfig.FLOWER_NUDGE, FieldConfig.FLOWER_LINEUP, 1.0));
    public static final List<Move> FLOWER_TO_FAR_CELL = path(Move.line("to the far cell", FieldConfig.FLOWER_LINEUP, FieldConfig.FAR_RETURN, 1.0));

    /** Far start, nobody tipped the HIVE: round to the near cell. */
    public static final List<Move> FAR_START_TO_NEAR_CELL = path(toLane(FieldConfig.START_FAR, LANE_FACING_WALL),
            Move.line("to the near cell", LANE_FACING_WALL, FieldConfig.NEAR_SPOT, 1.0));

    // =================================================================== TeleOp: hold a button to drive there
    /** Straight in front of the cell that is up, from anywhere. */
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

    /**
     * VKTelOp: beside the HIVE, in line with the cell that is up. From either end of the field it swings wide of the corner.
     * Keeps the robot's heading if the turret reaches the cell from there; without a turret the robot faces the cell.
     */
    public static List<Move> toShootingSpot(double[] from, boolean far, boolean turretAims) {
        double[] cell = FieldConfig.cell(false, far);
        double right = turretAims ? turn(0, from[2]) : 0;      // how far right of straight ahead the cell would be
        double[] spot = {FieldConfig.MID_SPOT[0], cell[1], Math.max(-REACH_LEFT_DEG, Math.min(REACH_RIGHT_DEG, right))};
        if (from[1] < 40) return path(Move.curve("shooting spot", from, spot, 1.0, spot[0], 20));
        if (from[1] > FieldConfig.FIELD_IN - 40) return path(Move.curve("shooting spot", from, spot, 1.0, from[0], 112, spot[0], 118));   // off the wall first: the rear FLOWER is beside it
        return path(Move.line("shooting spot", from, spot, 1.0));
    }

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

    // =================================================================== one smooth move
    /**
     * One smooth move of the robot centre, in RED coordinates. A Bezier curve (a line is a curve
     * with no control points) plus a heading that turns linearly from the start heading to the end
     * heading and is finished at fraction {@code headingDoneAt} of the path.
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

    }
}
