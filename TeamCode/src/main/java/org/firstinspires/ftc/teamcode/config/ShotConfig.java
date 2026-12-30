package org.firstinspires.ftc.teamcode.config;

/**
 * SHOT SPEED TABLE and shooting rules. This is the ONLY place shot RPM is decided
 * (autonomous and TeleOp both read it through subsystems/ShotTable).
 *
 * HOW TO ADD A MEASURED POINT: add ONE line to POINTS: {distance in inches, RPM}.
 * Read the distance from the Driver Station line "Shot range", find the RPM that scores
 * there, add the row. Order does not matter. The RPM follows a straight line through the points,
 * and keeps going down that line closer than the first point. Further than the last point it stays at the last RPM: a guess there overshoots.
 */
public final class ShotConfig {
    private ShotConfig() { }

    /**
     * Distance = floor inches from the robot's centre to the CELL REFERENCE POINT: the midpoint of the bottom
     * edge of the cell's outward-facing face (cell up), dropped straight down to the floor.
     */
    public static final double[][] POINTS = {
            {41.0, 1675.0},
            {58.0, 1780.0},   // field corner: scores well here
    };

    /**
     * Closer than this (inches, same number as the "Distance" telemetry line) a shot can't go in, so VKTelOp
     * refuses to shoot. GUESS = the closest table point: drive in
     * until shots stop scoring, read "Distance", and put that number here.
     */
    public static final double MIN_SHOT_DISTANCE_IN = 24.0;

    /** Target RPM is rounded to this step so the motors are not re-commanded for tiny pose changes. */
    public static final double RPM_STEP = 1.0;

    /** Each flywheel counts as ready when it is within this many RPM of the target. */
    public static final double READY_TOLERANCE_RPM = 60.0;   // was 200: that let shots go 200 RPM too fast or too slow
    /** Or within this many RPM once the speed has stopped changing: then waiting longer doesn't help (low battery, PIDF off). */
    public static final double STEADY_TOLERANCE_RPM = 200.0;
    /** ...and must stay there this long (seconds) so a passing wobble does not trigger a feed. */
    public static final double READY_HOLD_SECONDS = 0.05;
    /** Delay before reporting a persistent launcher speed problem. */
    public static final double MAX_SPINUP_WAIT_SECONDS = 1.5;

    // ---- launcher velocity PIDF (was only set in the Two Ball Spin test OpMode) -------------------
    public static final double LAUNCHER_P = 100.0;
    public static final double LAUNCHER_I = 0.0;
    public static final double LAUNCHER_D = 0.0;
    public static final double LAUNCHER_F = 12.4;

    /** Transfer roller speed while shooting. */
    public static final double TRANSFER_RPM = 800.0;       // was 500 (TwoBallSpinTest start); motor max ~1150
    /** Intake + transfer run this long per shot: all 4 balls. Auto and TeleOp. */
    public static final double FEED_SECONDS = 2.0;
    /** The balls go when the flywheels are ready, at the latest this long after the trigger (or after arriving, in the auto). */
    public static final double SHOT_WAIT_SECONDS = 1.5;
}
