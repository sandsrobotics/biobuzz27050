package org.firstinspires.ftc.teamcode.config;

/** The Limelight (AprilTags on the HIVE), and the HIVE WEBCAM on the turret (CameraAimTeleOp). */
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

    // ---- HIVE WEBCAM (Logitech on the turret, read with the SDK's OpenCV AprilTag finder) ----
    /** Name in the Driver Station configuration. */
    public static final String HIVE_WEBCAM = "camera";
    /** 640x480 has lens calibration in the SDK for the Logitech webcams; without it range/angle are wrong. */
    public static final int HIVE_WIDTH = 640, HIVE_HEIGHT = 480;
    /**
     * Ignore a cell unless this many percent of its 4 tags are in the picture. From ONE tag (25) the SDK still works out a
     * position, but it jumps around by many inches.
     */
    public static final int MIN_CELL_PERCENT = 50;
    /** Higher = faster but sees tags only from closer. Try 3 if the loop is slow. */
    public static final float HIVE_DECIMATION = 2.0f;
    /** Manual exposure (ms) stops motion blur; 0 = auto. Try 6 with gain 200 if tags drop out while turning. */
    public static final int HIVE_EXPOSURE_MS = 0;
    public static final int HIVE_GAIN = 200;
    /** true if the webcam is mounted upside down (picture flipped, left and right swapped). */
    public static final boolean HIVE_WEBCAM_UPSIDE_DOWN = false;
}
