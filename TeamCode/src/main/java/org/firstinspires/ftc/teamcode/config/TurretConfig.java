package org.firstinspires.ftc.teamcode.config;

/**
 * THE TURRET: two Axon servos in positional (servo) mode turn the launcher left/right. They have no
 * feedback wire, so the code assumes the turret starts STRAIGHT AHEAD and estimates its angle from
 * what it was told and how fast it moves. Angles are degrees, clockwise (to the right) from straight ahead.
 * Used by subsystems/Turret and opmodes/teleop/CameraAimTeleOp.
 */
public final class TurretConfig {
    private TurretConfig() { }

    // ---- servos (Expansion Hub servo ports 0 and 2). servo5B is the FLOWER ARM, not the turret. ----
    public static final String RIGHT_SERVO = "servo0B";
    public static final String LEFT_SERVO = "servo2B";   // skipped if not in the configuration
    /** Servo position with the turret STRAIGHT AHEAD. Measured with the turret raw test (Dec 27 2026). */
    public static final double RIGHT_CENTER = 0.174;
    public static final double LEFT_CENTER = 0.228;
    /** true = the left servo moves opposite to the right one. false = both the same way (current guess). */
    public static final boolean LEFT_OPPOSITE = false;   // TODO: confirm; the servos fought with true
    /** TODO: flip if a positive angle turns the launcher LEFT. Flips both servos. */
    public static final boolean REVERSED = false;
    /** TODO: turret ring teeth / servo gear teeth (servo degrees per turret degree). */
    public static final double GEAR_RATIO = 1.0;
    /** TODO: servo travel in degrees for position 0 -> 1 (check Axon Studio). */
    public static final double SERVO_RANGE_DEG = 355.0;
    /** How far the turret may turn each way. TODO: keep inside the real hard stops / wiring. */
    public static final double MIN_DEG = -90.0, MAX_DEG = 90.0;
    /** Guessed turret speed for the angle estimate. TODO: time a real sweep. Lower = more cautious "aimed". */
    public static final double SPEED_DEG_PER_SEC = 360.0;

    // ---- where things are mounted (inches). Robot center = the Pinpoint tracking point. --------
    /** Turret pivot (center of the ring) from the robot center: + forward, + left. TODO: measure. */
    public static final double PIVOT_FORWARD_IN = 0.0, PIVOT_LEFT_IN = 0.0;
    /** Webcam lens from the turret pivot, with the turret straight ahead: + forward, + right. TODO: measure. */
    public static final double CAMERA_FORWARD_IN = 0.0, CAMERA_RIGHT_IN = 0.0;
    /** How far the webcam is tipped UP, degrees. TODO: measure (a phone level app works). */
    public static final double CAMERA_PITCH_DEG = 0.0;

    // ---- auto aim (CameraAimTeleOp) ----------------------------------------------------------
    // How it works: each camera frame gives the cell's spot on the field (camera + odometry at the
    // moment the frame was taken). Those spots are averaged, because the hive doesn't move. Every
    // loop the turret points from where the robot is NOW to that averaged spot, so driving,
    // strafing and turning are followed at full loop speed without waiting for the camera.

    /** Trim, degrees: + aims further RIGHT. If shots all land to one side, adjust this. */
    public static final double AIM_TRIM_DEG = 0.0;
    /** How much each new frame moves the averaged cell spot (0-1). Wobbly: LOWER. Slow to settle: RAISE. */
    public static final double CELL_SMOOTHING = 0.2;
    /** A frame whose cell spot is this far (inches) from the average is ignored as a bad reading... */
    public static final double OUTLIER_IN = 10.0;
    /** ...unless this many in a row are all off: then the average jumps to the newest (odometry slipped). */
    public static final int OUTLIER_RESET_FRAMES = 4;
    /** Frames taken while the robot turned faster than this (deg/s) are skipped: blurry and timing-sensitive. */
    public static final double MAX_TURN_RATE_FOR_CAMERA = 200.0;
    /** Frames taken while the turret was still this far (deg) from its target are skipped. */
    public static final double MAX_TURRET_LAG_FOR_CAMERA = 4.0;
    /** Aim this far ahead (seconds) of the robot's motion, to make up for the servo's delay. LAGS behind
     *  when strafing: RAISE. Overshoots when you stop: LOWER. */
    public static final double LEAD_S = 0.06;
    /** "Aimed" = the camera sees the launcher within this many degrees of the cell. */
    public static final double AIM_TOLERANCE_DEG = 1.5;
    /** "Aimed" = the turret is within this many degrees of where it was told to go. */
    public static final double TURRET_TOLERANCE_DEG = 2.0;
    /** VKTelOp shoots when the turret is within this many degrees of the averaged cell spot. */
    public static final double SHOOT_TOLERANCE_DEG = 3.0;
    /** Hand aiming speed (D-pad left/right with aim OFF). */
    public static final double NUDGE_DEG_PER_SEC = 60.0;
}
