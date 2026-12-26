package org.firstinspires.ftc.teamcode.config;

/** The Limelight (AprilTags on the HIVE). */
public final class VisionConfig {
    private VisionConfig() { }

    // ---- Limelight 3A ----------------------------------------------------------------------
    public static final String LIMELIGHT_NAME = "limelight";
    /** Pipeline slot of the AprilTag pipeline (rookie's value 3; the old repo said 0). Change here. */
    public static final int APRILTAG_PIPELINE = 3;
    public static final int POLL_RATE_HZ = 100;
    /** The Limelight turns with the turret (rookie's design). false = fixed to the robot body. */
    public static final boolean CAMERA_ON_TURRET = true;
    /** Degrees the camera points right of the turret's zero. */
    public static final double CAMERA_YAW_OFFSET_DEGREES = 0.0;
    /** tx that means "shooter exactly on target" (0 unless the camera is not lined up with it). */
    public static final double AIM_TARGET_TX_DEGREES = 0.0;

    // ---- tags: RED 30-37, BLUE 38-45. Each cell has 4 tags. -------------------------------
    public static final int RED_TAG_MIN = 30, RED_TAG_MAX = 37;
    public static final int BLUE_TAG_MIN = 38, BLUE_TAG_MAX = 45;
    public static final double MAX_FRAME_AGE_MS = 300.0;        // older frames are ignored
    /** Only the camera may correct odometry aim by up to this much; bigger = ignore as bad. */
    public static final double MAX_VISION_CORRECTION_DEGREES = 12.0;
    /** How much of the camera's measured error is applied per frame (0..1). */
    public static final double VISION_GAIN = 0.6;
    public static final double TX_DEADBAND_DEGREES = 1.0;
    public static final boolean LATENCY_COMPENSATION = true;
    public static final int HISTORY_SIZE = 64;                  // turret/heading samples for latency maths

    // ---- up-cell detection (HiveCamera) -----------------------------------------------------
    public static final double UP_CELL_LOWER_BY_INCHES = 4.0;   // tags on the DOWN cell sit this much lower
    public static final long UP_CELL_MAX_AGE_MS = 250;
}
