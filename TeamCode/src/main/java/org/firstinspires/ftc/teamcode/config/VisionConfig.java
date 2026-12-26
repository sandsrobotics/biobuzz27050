package org.firstinspires.ftc.teamcode.config;

/** The Limelight (AprilTags on the HIVE). */
public final class VisionConfig {
    private VisionConfig() { }

    // ---- Limelight 3A ----------------------------------------------------------------------
    public static final String LIMELIGHT_NAME = "limelight";
    /** Pipeline slot of the AprilTag pipeline (rookie's value 3; the old repo said 0). Change here. */
    public static final int APRILTAG_PIPELINE = 3;
    public static final int POLL_RATE_HZ = 100;
    /** Limelight tx that means the robot front faces the tag. */
    public static final double AIM_TARGET_TX_DEGREES = 0.0;

    // ---- tags: RED 30-37, BLUE 38-45. Each cell has 4 tags. -------------------------------
    public static final int RED_TAG_MIN = 30, RED_TAG_MAX = 37;
    public static final int BLUE_TAG_MIN = 38, BLUE_TAG_MAX = 45;
    public static final double MAX_FRAME_AGE_MS = 300.0;        // older frames are ignored
    // ---- up-cell detection (HiveCamera) -----------------------------------------------------
    public static final double UP_CELL_LOWER_BY_INCHES = 4.0;   // tags on the DOWN cell sit this much lower
    public static final long UP_CELL_MAX_AGE_MS = 250;
}
