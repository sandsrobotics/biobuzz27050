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
    /** The first shot may wait this long: the flywheels start from standstill. Later shots: ShotConfig.SHOT_WAIT_SECONDS. */
    public static final double FIRST_SHOT_WAIT_SECONDS = 3.0;

    // ---- collecting -----------------------------------------------------------------------
    public static final double INTAKE_POWER = 1.0;
    public static final double GARDEN_DWELL_SECONDS = 2.0;   // GUESS: sit in the corner with the intake running
    public static final double FLOWER_DWELL_SECONDS = 2.5;   // intake running: half before and half after the nudge to the left

    // ---- moving ---------------------------------------------------------------------------
    /** A drive step is done this close to its end point (inches). */
    public static final double ARRIVE_TOLERANCE_IN = 2.0;

    // ---- far start (AutoRedFar / AutoBlueAud) -------------------------------------------------
    /** Wait this long for our partner to tip the HIVE, then drive round and shoot the near cell instead. */
    public static final double WAIT_FOR_PARTNER_TIP_SECONDS = 5.0;
}
