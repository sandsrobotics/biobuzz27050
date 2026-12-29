package org.firstinspires.ftc.teamcode.config;

/**
 * SHOT SPEED TABLE and shooting rules. This is the ONLY place shot RPM is decided
 * (autonomous and TeleOp both read it through subsystems/ShotTable).
 *
 * HOW TO ADD A MEASURED POINT: add ONE line to POINTS: {distance in inches, RPM}.
 * Read the distance from the Driver Station line "Shot range", find the RPM that scores
 * there, add the row. Order does not matter. The RPM follows a straight line through the points,
 * and keeps going along that line past the first and last point.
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
     * refuses to start a burst and stops one that is running. GUESS = the closest table point: drive in
     * until shots stop scoring, read "Distance", and put that number here.
     */
    public static final double MIN_SHOT_DISTANCE_IN = 24.0;

    /** Target RPM is rounded to this step so the motors are not re-commanded for tiny pose changes. */
    public static final double RPM_STEP = 1.0;

    /** Each flywheel counts as ready when it is within this many RPM of the target. */
    public static final double READY_TOLERANCE_RPM = 120.0;
    /** ...and must stay there this long (seconds) so a passing wobble do
     * es not trigger a feed. */
    public static final double READY_HOLD_SECONDS = 0.05;
    /** Delay before reporting a persistent launcher speed problem. */
    public static final double MAX_SPINUP_WAIT_SECONDS = 1.5;
    /** The front of the chassis may be this far from the cell bearing and still count as aimed. */
    public static final double CHASSIS_AIM_TOLERANCE_DEGREES = 5.0;
    /** Recent camera tx may add this much residual aim error. */
    public static final double AIM_TOLERANCE_DEGREES = 2.0;

    // ---- launcher velocity PIDF (was only set in the Two Ball Spin test OpMode) -------------------
    public static final double LAUNCHER_P = 100.0;
    public static final double LAUNCHER_I = 0.0;
    public static final double LAUNCHER_D = 0.0;
    public static final double LAUNCHER_F = 12.4;

    /** Transfer roller speed while shooting. */
    public static final double TRANSFER_RPM = 800.0;       // was 500 (TwoBallSpinTest start); motor max ~1150
    /** TeleOp burst: after one tap the gates stay open and the intake feeds for this long (all balls go out in one burst). */
    public static final double BURST_SECONDS = 4.5;
    /**
     * During a burst the feed PAUSES when either flywheel falls this many RPM under the target (a ball just
     * took its speed), so the next ball doesn't go out slow and short. BURST_SECONDS counts only feeding time.
     */
    public static final double FEED_PAUSE_DROP_RPM = 100.0;
    /** ...and starts again once both flywheels are back within this many RPM of the target. */
    public static final double FEED_RESUME_RPM = 40.0;
    /** If the flywheels are not at speed and the chassis is not aimed this long after the tap, the burst is cancelled. */
    public static final double BURST_READY_TIMEOUT_SECONDS = 4.0;
}
