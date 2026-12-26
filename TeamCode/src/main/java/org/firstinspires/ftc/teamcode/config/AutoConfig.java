package org.firstinspires.ftc.teamcode.config;

/**
 * LEAN AUTO tuning: switches, timing, power, speed. Route GEOMETRY is in FieldConfig (poses)
 * and opmodes/auto/MatchRoute (the moves). GUESS = a number nobody has measured yet.
 */
public final class AutoConfig {
    private AutoConfig() { }

    // ---- switches ------------------------------------------------------------------------
    /** Partner leaves its 4 preloads on the floor on OUR side and drives away: go get them. */
    public static final boolean PARTNER_SWEEP = false;
    /** Optional side FLOWER pass. Off for the current two-tip route from the supplied path file. */
    public static final boolean SIDE_FLOWER_AFTER = false;

    // ---- speed (in/s, in/s^2). Raise in steps of 5 and only after a clean full run. ---------
    public static final double MAX_VELOCITY = 45.0;
    public static final double MAX_ACCELERATION = 30.0;
    public static final double MAX_DECELERATION = 35.0;

    // ---- shooting -------------------------------------------------------------------------
    public static final double FEED_SECONDS = 2.0;          // supplied route uses a 2 s feed for each volley
    public static final double CHASSIS_AIM_SETTLE_SECONDS = 0.10;
    /** Start feeding when within this many inches of the shot spot (before the robot has stopped). */
    public static final double EARLY_FEED_RADIUS_IN = 2.5;
    public static final double TIP_WATCH_SECONDS = 0.5;      // let the HIVE swing, then look

    // ---- collecting -----------------------------------------------------------------------
    public static final double INTAKE_POWER = 1.0;
    public static final double GARDEN_DWELL_SECONDS = 0.3;   // GUESS (was 0.4)
    public static final double FLOWER_DWELL_SECONDS = 0.9;   // GUESS: TEST how long 4 balls take (was 1.2)

    // ---- moving ---------------------------------------------------------------------------
    /** A drive step is done this close to its end point (inches). */
    public static final double ARRIVE_TOLERANCE_IN = 2.0;
    /** Driving into a wall-hugging step: next step starts this far before the end of the last. */
    public static final double DEFAULT_BLEND_IN = 6.0;
    /** Path speed slowdown for curves, used ONLY by the time estimate (GUESS). */
    public static final double CURVE_TIME_FACTOR = 1.12;
}
