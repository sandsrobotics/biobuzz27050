package org.firstinspires.ftc.teamcode.config;

/**
 * THE FIELD. Every number about where things are on the field lives here.
 * No FTC imports on purpose, so laptop tests can read it.
 *
 * Coordinates are RED-side inches in the Pedro frame: (0,0) is the corner where the RED wall
 * meets the AUDIENCE wall, x grows toward BLUE, y grows away from the audience.
 * Heading is where the INTAKE points: 0 = toward blue, 90 = away from audience,
 * 180 = toward the red wall, 270 = toward the audience wall.
 * Blue is always "red rotated 180 degrees about the field centre" (done by FieldConfig.rotate).
 *
 * "SOURCE" notes: MANUAL = BIOBUZZ Competition Manual (TU15), GUESS = measure it, REPO = taken
 * from our existing code.
 */
public final class FieldConfig {
    private FieldConfig() { }

    // ---- the one place the field size is decided -----------------------------------------
    /** Pedro Pathing field image/coordinate span. Keep this in sync with the 141.5 in visualizer. */
    public static final double FIELD_IN = 141.5;
    public static final double CENTER = FIELD_IN / 2.0;

    // ---- the robot -----------------------------------------------------------------------
    public static final double ROBOT_SIZE_IN = 17.625;          // measured, flower arm UP
    public static final double ROBOT_HALF_IN = ROBOT_SIZE_IN / 2.0;
    /** How far the flower arm sticks out past the FRONT (intake side) when it is down. Measured 6-8 in: keep the longest. */
    public static final double FLOWER_ARM_REACH_IN = 8.0;
    /** Gap left between the lowered arm's tip and the field wall at a FLOWER. */
    public static final double ARM_WALL_GAP_IN = -3.5;
    /** Robot centre to the wall when picking up from a FLOWER with the arm down. */
    public static final double FLOWER_STOP_IN = ROBOT_HALF_IN + FLOWER_ARM_REACH_IN + ARM_WALL_GAP_IN;
    /** Extra clearance the collision test demands from walls and obstacles. */
    public static final double CLEARANCE_IN = 0.2;

    // ---- the HIVE (red hive is the one nearer the red wall) -------------------------------
    /** REPO/CAD: the two HIVE axes are 25.5 in apart, centred on the field. */
    public static final double RED_HIVE_X = CENTER - 12.75;
    public static final double BLUE_HIVE_X = CENTER + 12.75;
    /** CAD: CELL origins are 16.5 in either side of the field centre (along y). */
    public static final double NEAR_CELL_Y = CENTER - 16.5;     // audience-side cell
    public static final double FAR_CELL_Y = CENTER + 16.5;      // rear cell
    /** Keep-out box around the whole HIVE frame (half sizes). MANUAL ~49.5 x 39 in. GUESS orientation. */
    public static final double HIVE_KEEPOUT_HALF_X = 24.7;
    public static final double HIVE_KEEPOUT_HALF_Y = 19.5;

    /** MANUAL 10.3.1: the up cell starts with 3 NECTAR in it. */
    public static final int NECTAR_IN_UP_CELL = 3;
    /** GUESS: balls in the up cell that tip the HIVE (3 nectar + 4 preloads). Only used when no camera sees the HIVE. */
    public static final int BALLS_TO_TIP = 7;

    // ---- FLOWERS: footprints on the perimeter wall (red coordinates) ----------------------
    public static final double FLOWER_WIDTH_IN = 8.0;           // GUESS: measure
    public static final double FLOWER_DEPTH_IN = 4.0;            // GUESS: how far it sticks out of the wall (robot front must stop here)
    /** Centre of each FLOWER along its wall. REAR = far wall near red, SIDE = red wall. */
    public static final double REAR_FLOWER_X = 48.3;             // REPO
    public static final double SIDE_FLOWER_Y = 47.3;             // REPO


    /** RED loading zone box {xMin, yMin, xMax, yMax} against the red wall. GUESS from where the repo parks: measure. */
    public static final double[] LOADING_ZONE = {0, 94.5, 11, 117.5};

    // ---- poses {x, y, heading degrees} (RED) ----------------------------------------------
    public static final double[] START = {58, 8, 90};              // NEAR start (auto + TeleOp): back to the wall by our GARDEN, facing the near cell
    /**
     * The other start: back against the wall behind the FAR cell, facing it, right side just left of the centre seam (C/D).
     * MANUAL G304: anywhere touching the wall, fully on our side, not touching a FLOWER, not in the LOADING ZONE.
     */
    public static final double[] START_FAR = {58, 133.5, 270};
    /** Move straight forward from the wall before turning toward the garden. */
    public static final double[] START_CLEAR = {START[0], 14, START[2]};
    /**
     * GARDEN: the balls lie along the AUDIENCE wall (x 1 to 10, about 1.5 in off the wall). The robot comes in turned to
     * GARDEN_ANGLE, so its FRONT LEFT corner is on that wall and no ball slips past it. It slides along the wall like that
     * to GARDEN_AT_BALLS, then straightens out flat into the corner (GARDEN_IN), intake on.
     */
    public static final double GARDEN_ANGLE = 180;
    public static final double GARDEN_SWEEP_Y = ROBOT_HALF_IN - 0.9;       // robot flat along the wall. Raise only if it scrapes
    /** Same wall contact with only the corner touching: the turned robot needs more room. */
    private static final double TURNED = Math.toRadians(GARDEN_ANGLE - 180);
    public static final double GARDEN_CORNER_Y = GARDEN_SWEEP_Y + ROBOT_HALF_IN * (Math.cos(TURNED) + Math.sin(TURNED) - 1);
    public static final double[] GARDEN_LINEUP = {27, GARDEN_CORNER_Y, GARDEN_ANGLE};
    public static final double[] GARDEN_AT_BALLS = {11, GARDEN_CORNER_Y, GARDEN_ANGLE};    // front right corner almost on the red wall
    public static final double[] GARDEN_IN = {8.1, GARDEN_SWEEP_Y, 180};    // front 0.8 in off the red wall. Lower x = deeper
    /** Far shot spot: tuned to about 1690 RPM from the rear cell. */
    public static final double[] FAR_SPOT = {38.6, 126.1, 291.0};
    /** Facing the rear FLOWER: the arm is lowered here, then the robot drives straight in. */
    public static final double[] FLOWER_LINEUP = {REAR_FLOWER_X, 113, 90};
    public static final double[] FLOWER_IN = {REAR_FLOWER_X, FIELD_IN - FLOWER_STOP_IN, 90};   // arm over the FLOWER, just off the wall
    /** Halfway through the pickup the robot shifts this far to its LEFT, to shake loose a ball that is stuck. */
    public static final double FLOWER_NUDGE_IN = 1.0;
    public static final double[] FLOWER_NUDGE = {FLOWER_IN[0] - FLOWER_NUDGE_IN, FLOWER_IN[1], FLOWER_IN[2]};
    /** Second far shot: same spot, but the body only turns part way back; the turret aims from here. */
    public static final double[] FAR_RETURN = {38.6, 126.1, 5.0};
    /** Near shots: diagonal to the cell, clear of a partner on the NEAR start. The turret aims ~40 deg RIGHT from here. */
    public static final double[] NEAR_SPOT = {34, 26, 90};
    /** The open lane between the HIVE and the red wall: the way round to the other end of the field. */
    public static final double LANE_X = 24, LANE_Y = 72;
    /** TeleOp left bumper: near cell up = the START spot (our main shooting spot); far cell up = in front of the far cell. */
    public static final double[] FRONT_NEAR = START, FRONT_FAR = {60, 127.5, 270};
    /** CENTRE-WEST spot used by TeleOp button A; its heading is set for the chosen cell in MatchTeleOp. */
    public static final double[] MID_SPOT = {22, 72, 0};
    public static final double[] PARK = {11.9421, 105.527, 90};   // supplied loading-zone endpoint (TeleOp park button)
    public static final double[] AUTO_PARK = {13, 105.527, 90};   // loading zone, 4 in off the wall (match auto)

    // ---- helpers (pure maths) ---------------------------------------------------------------
    public static double rotX(boolean blue, double x) { return blue ? FIELD_IN - x : x; }
    public static double rotY(boolean blue, double y) { return blue ? FIELD_IN - y : y; }
    public static double rotHeading(boolean blue, double deg) {
        double h = blue ? deg + 180.0 : deg;
        h %= 360.0;
        return h < 0 ? h + 360.0 : h;
    }

    /**
     * The start pose (RED frame) for a real side of the field. The NEAR start (START) is on the AUDIENCE wall for red. Blue is
     * turned 180 degrees, so blue's is on the SCORING table wall.
     */
    public static double[] start(boolean blue, boolean scoringSide) { return blue == scoringSide ? START : START_FAR; }

    /** True if an alliance's near/far cell is physically the REAR one (away from the audience). */
    public static boolean isRear(boolean blue, boolean far) { return blue != far; }

    /** {x, y} of a CELL in real field coordinates for the given alliance. */
    public static double[] cell(boolean blue, boolean far) {
        double y = far ? FAR_CELL_Y : NEAR_CELL_Y;
        return new double[] {rotX(blue, RED_HIVE_X), rotY(blue, y)};
    }
}
