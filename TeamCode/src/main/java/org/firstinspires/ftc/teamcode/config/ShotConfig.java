package org.firstinspires.ftc.teamcode.config;

/**
 * SHOT SPEED TABLE and shooting rules. This is the ONLY place shot RPM is decided
 * (autonomous and TeleOp both read it through subsystems/ShotTable).
 *
 * HOW TO ADD A MEASURED POINT: add ONE line to POINTS: {distance in inches, RPM}.
 * Read the distance from the Driver Station line "Shot range", find the RPM that scores
 * there, add the row. Order does not matter. Between points the RPM is linearly interpolated;
 * outside the table it stays at the nearest point.
 */
public final class ShotConfig {
    private ShotConfig() { }

    public static final double[][] POINTS = {
            {24.0, 1650.0},   // directly in front of the HIVE (the 24 in distance is a GUESS: measure it)
            {41.5, 1750.0},   // auto start spot
            {68.5, 1750.0},   // far corner (9, 9) facing the HIVE
    };

    /** Target RPM is rounded to this step so the motors are not re-commanded for tiny pose changes. */
    public static final double RPM_STEP = 10.0;

    /** Flywheel counts as "at speed" at this share of target (both motors). */
    public static final double READY_FRACTION = 0.95;
    /** ...and must stay there this long (seconds) so a passing wobble does not trigger a feed. */
    public static final double READY_HOLD_SECONDS = 0.05;
    /** Auto and TeleOp feed anyway after this long even if the RPM never gets there. */
    public static final double MAX_SPINUP_WAIT_SECONDS = 1.5;
    /** The turret may be this many degrees off its goal and still count as aimed. */
    public static final double AIM_TOLERANCE_DEGREES = 2.0;

    // ---- launcher velocity PIDF (was only set in the Two Ball Spin test OpMode) -------------------
    public static final double LAUNCHER_P = 100.0;
    public static final double LAUNCHER_I = 0.0;
    public static final double LAUNCHER_D = 0.0;
    public static final double LAUNCHER_F = 12.4;

    /** TeleOp: the feeder pair runs at this steady RPM while shooting. */
    public static final double TRANSFER_RPM = 1000.0;
    /** TeleOp burst: after one tap the gates stay open and the intake feeds for this long (all balls go out in one burst). */
    public static final double BURST_SECONDS = 4.5;
    /** If the flywheels are not at speed and the turret is not aimed this long after the tap, the burst is cancelled. */
    public static final double BURST_READY_TIMEOUT_SECONDS = 4.0;
}
