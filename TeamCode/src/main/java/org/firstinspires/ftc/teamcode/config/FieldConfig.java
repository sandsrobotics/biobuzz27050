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
    public static final double ROBOT_SIZE_IN = 18.0;            // MANUAL R102 / measured
    public static final double ROBOT_HALF_IN = ROBOT_SIZE_IN / 2.0;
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

    // ---- FLOWERS: footprints on the perimeter wall (red coordinates) ----------------------
    public static final double FLOWER_WIDTH_IN = 8.0;           // GUESS: measure
    public static final double FLOWER_DEPTH_IN = 4.0;            // GUESS: how far it sticks out of the wall (robot front must stop here)
    /** Centre of each FLOWER along its wall. REAR = far wall near red, SIDE = red wall. */
    public static final double REAR_FLOWER_X = 47.3;             // REPO
    public static final double SIDE_FLOWER_Y = 47.3;             // REPO


    /** RED loading zone box {xMin, yMin, xMax, yMax} against the red wall. GUESS from where the repo parks: measure. */
    public static final double[] LOADING_ZONE = {0, 94.5, 11, 117.5};

    // ---- poses {x, y, heading degrees} (RED) ----------------------------------------------
    public static final double[] START = {53, 9, 90};              // latest supplied path start; front faces near HIVE
    /**
     * MANUAL G304 has no fixed start spots: anywhere touching the perimeter wall, fully on our side (red =
     * tile columns A-C, x below CENTER), not touching a FLOWER, not in the LOADING ZONE.
     * On the robot, the y = 0 wall in our frame is the SCORING side (checked on the field 2026-12-28).
     * SCORING-side start = the auto's START: back against the y = 0 wall, facing the HIVE.
     */
    public static final double[] START_SCORING = START;
    /**
     * AUDIENCE-side start: back against the far (y = FIELD_IN) wall, facing the HIVE, right side just left of
     * the centre tile seam (C/D). Robot centre = Pinpoint tracking centre.
     */
    public static final double[] START_AUDIENCE = {CENTER - ROBOT_HALF_IN - 0.5, FIELD_IN - ROBOT_HALF_IN, 270};
    /** Move straight forward from the wall before turning toward the garden. */
    public static final double[] START_CLEAR = {START[0], 14, START[2]};
    /** After the preload, turn left 90 degrees from the configured start heading to face the garden route. */
    public static final double START_GARDEN_HEADING = 180.0;
    public static final double[] START_GARDEN = {START_CLEAR[0], START_CLEAR[1], START_GARDEN_HEADING};
    public static final double[] GARDEN_LINEUP = {27.7855, 12.4202, START_GARDEN_HEADING};
    public static final double[] GARDEN_IN = {12, 14, START_GARDEN_HEADING}; // intake reaches garden with robot body clear of both walls
    public static final double[] FAR_SPOT = {47.3, 118, 285.0};   // user path endpoint heading
    public static final double[] FLOWER_IN = {47.3, 128.5, 90};   // TUNE: intake touching the rear FLOWER
    /** Heading at the end of the flower return path (used as the dynamic park path start). */
    public static final double[] FAR_RETURN = {47.3, 118, 280.0};
    public static final double[] NEAR_SPOT = {40, 24, 58.6};      // front of chassis faces the audience HIVE cell
    public static final double[] SIDE_LINEUP = {24, 47.3, 180};
    public static final double[] SIDE_IN = {13.5, 47.3, 180};     // TUNE: intake touching the side FLOWER
    public static final double[] SWEEP_LINEUP = {38, 122, 180};
    public static final double[] SWEEP_END = {16, 132, 180};      // TUNE: where the partner leaves balls
    /** CENTRE-WEST spot used by TeleOp button A; its heading is set for the chosen cell in MatchTeleOp. */
    public static final double[] MID_SPOT = {22, 72, 0};
    public static final double[] PARK = {11.9421, 105.527, 90};   // supplied loading-zone endpoint

    // ---- helpers (pure maths) ---------------------------------------------------------------
    public static double rotX(boolean blue, double x) { return blue ? FIELD_IN - x : x; }
    public static double rotY(boolean blue, double y) { return blue ? FIELD_IN - y : y; }
    public static double rotHeading(boolean blue, double deg) {
        double h = blue ? deg + 180.0 : deg;
        h %= 360.0;
        return h < 0 ? h + 360.0 : h;
    }

    /** The TeleOp start pose (RED frame) for the side the robot starts on. */
    public static double[] start(boolean scoringSide) { return scoringSide ? START_SCORING : START_AUDIENCE; }

    /** True if an alliance's near/far cell is physically the REAR one (away from the audience). */
    public static boolean isRear(boolean blue, boolean far) { return blue != far; }

    /** {x, y} of a CELL in real field coordinates for the given alliance. */
    public static double[] cell(boolean blue, boolean far) {
        double y = far ? FAR_CELL_Y : NEAR_CELL_Y;
        return new double[] {rotX(blue, RED_HIVE_X), rotY(blue, y)};
    }
}
