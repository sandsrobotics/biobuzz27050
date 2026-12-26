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
    /** MANUAL: interior of the perimeter is about 144 x 144 in. Change ONLY here (e.g. 141.5). */
    public static final double FIELD_IN = 144.0;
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
    public static final double[] START = {53, 9, 90};             // back against the audience wall
    public static final double[] GARDEN_LINEUP = {28, 9.3, 180};
    public static final double[] GARDEN_IN = {10.5, 9.3, 180};    // intake 1.5 in from the corner
    public static final double[] FAR_SPOT = {47.3, 118, 340};     // shoots the rear cell (340 = 20 deg right of 0: turret has room both ways)
    public static final double[] FLOWER_IN = {47.3, 128.5, 90};   // TUNE: intake touching the rear FLOWER
    public static final double[] NEAR_SPOT = {40, 24, 90};        // shoots the audience cell
    public static final double[] SIDE_LINEUP = {24, 47.3, 180};
    public static final double[] SIDE_IN = {13.5, 47.3, 180};     // TUNE: intake touching the side FLOWER
    public static final double[] SWEEP_LINEUP = {38, 122, 180};
    public static final double[] SWEEP_END = {16, 132, 180};      // TUNE: where the partner leaves balls
    /** TeleOp Back button: robot corner-tight in the red/audience corner, facing away from the audience. Blue rotates. */
    /** CENTRE-WEST SPOT, used by TeleOp button A: the turret reaches BOTH cells from here (about 40 in away). */
    public static final double[] MID_SPOT = {22, 72, 350};
    public static final double[] RESET_CORNER = {9, 9, 90};
    public static final double[] PARK = {17, 106, 90};            // partly inside the LOADING ZONE

    // ---- helpers (pure maths) ---------------------------------------------------------------
    public static double rotX(boolean blue, double x) { return blue ? FIELD_IN - x : x; }
    public static double rotY(boolean blue, double y) { return blue ? FIELD_IN - y : y; }
    public static double rotHeading(boolean blue, double deg) {
        double h = blue ? deg + 180.0 : deg;
        h %= 360.0;
        return h < 0 ? h + 360.0 : h;
    }

    /** True if an alliance's near/far cell is physically the REAR one (away from the audience). */
    public static boolean isRear(boolean blue, boolean far) { return blue != far; }

    /** {x, y} of a CELL in real field coordinates for the given alliance. */
    public static double[] cell(boolean blue, boolean far) {
        double y = far ? FAR_CELL_Y : NEAR_CELL_Y;
        return new double[] {rotX(blue, RED_HIVE_X), rotY(blue, y)};
    }
}
