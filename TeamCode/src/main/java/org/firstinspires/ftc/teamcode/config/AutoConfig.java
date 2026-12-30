package org.firstinspires.ftc.teamcode.config;

/**
 * LEAN AUTO tuning: switches, timing, power, speed. Route GEOMETRY is in FieldConfig (poses)
 * and opmodes/auto/MatchRoute (the moves). GUESS = a number nobody has measured yet.
 */
public final class AutoConfig {
    private AutoConfig() { }

    // ---- speed (in/s, in/s^2). Raise in steps of 5 and only after a clean full run. ------------------
    public static final double MAX_VELOCITY = 55.0;
    /**
     * NO deceleration limit, on purpose. (And never an acceleration limit: Pedro 3.0.1 asks for (measured speed +
     * limit * loop time), which from a standstill is under 1% motor power, so the robot never starts moving.) Pedro still
     * brakes for the end of each path by itself.
     */
    public static final double MAX_DECELERATION = Double.POSITIVE_INFINITY;

    // ---- shooting -------------------------------------------------------------------------
    public static final double FEED_SECONDS = 2.0;          // supplied route uses a 2 s feed for each volley
    public static final double CHASSIS_AIM_SETTLE_SECONDS = 0.10;
    /** Not at speed or not aimed after this long: SKIP the shot (gates stay closed) so the auto can't freeze. */
    public static final double SHOT_WAIT_SECONDS = 3.0;
    /** After this many seconds of auto no new shot is started: go and park. */
    public static final double LAST_SHOT_START_SECONDS = 999.0;
    /** NEAR start only: not "ready" after this long = open the gates and SHOOT ANYWAY (never skip the preload). */
    public static final double FORCE_SHOT_SECONDS = 3.0;
    /** NEAR start only: the longest one pause for the flywheels to recover, and the longest one whole volley. */
    public static final double MAX_FEED_PAUSE_SECONDS = 0.5, MAX_VOLLEY_SECONDS = 4.0;

    // ---- collecting -----------------------------------------------------------------------
    public static final double INTAKE_POWER = 1.0;
    public static final double GARDEN_DWELL_SECONDS = 2.0;   // GUESS: sit on the balls with the intake running
    public static final double FLOWER_DWELL_SECONDS = 4.0;   // sit still with the intake running. Shorter when time is short, never below the next line
    public static final double FLOWER_DWELL_MIN_SECONDS = 1.5;   // GUESS: less than this is not worth the trip

    // ---- moving ---------------------------------------------------------------------------
    /** A drive step is done this close to its end point (inches). */
    public static final double ARRIVE_TOLERANCE_IN = 2.0;

    // ---- planning (MatchAuto decides what still fits) ----------------------------------------
    /** Be parked by this time. The auto lasts 30 s. */
    public static final double PARKED_BY_SECONDS = 999.0;
    /**
     * AutoRedFar / AutoBlueAud: the near cell is up first, so wait up to this long for our partner to tip the HIVE. Tipped:
     * go on at once with the full route (about 16 s). Not tipped: drive round, shoot the near cell, park (about 9 s).
     */
    public static final double WAIT_FOR_PARTNER_TIP_SECONDS = 8.0;
    /** Not tipped: true = park after that one shot, false = also fetch a FLOWER load and shoot it if time allows. */
    public static final boolean PARK_AFTER_NO_TIP_SHOT = true;
    /** For the time estimate: average driving speed (in/s), plus this long to start and settle each drive. */
    public static final double AVERAGE_SPEED = 34.0, DRIVE_OVERHEAD_SECONDS = 0.6;
}
