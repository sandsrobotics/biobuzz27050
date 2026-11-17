package org.firstinspires.ftc.teamcode;

/**
 * Central settings for the BioBuzz robot.
 *
 * Change hardware names here to match the Driver Station configuration. PedroPathing
 * setup and tuning live in {@code pedro.Constants}; autonomous poses and robot controls
 * live here.
 */
public final class RobotConfig {
    private RobotConfig() { }

    // Driver Station profile and hardware map names.
    public static final String DRIVER_STATION_CONFIGURATION = "2025_LK_SpinTake";
    public static final String FRONT_LEFT_MOTOR = "motor0";
    public static final String FRONT_RIGHT_MOTOR = "motor1";
    public static final String BACK_LEFT_MOTOR = "motor2";
    public static final String BACK_RIGHT_MOTOR = "motor3";
    public static final String LAUNCHER_MOTOR_1 = "motor0B";
    public static final String LAUNCHER_MOTOR_2 = "motor1B";
    public static final String INTAKE_MOTOR_1 = "motor2B";
    public static final String INTAKE_MOTOR_2 = "motor3B";
    public static final String COLOR_SENSOR = "color";
    public static final String PINPOINT = "odo";
    public static final String LIMELIGHT = "limelight";
    public static final int LIMELIGHT_HIVE_PIPELINE = 0;
    public static final int BIOBUZZ_HIVE_TAG_MIN_ID = 30;
    public static final int BIOBUZZ_HIVE_TAG_MAX_ID = 45;

    // Autonomous field coordinates in inches and degrees.
    public static final double RED_START_X = 9.0;
    public static final double RED_START_Y = 72.0;
    public static final double RED_START_HEADING_DEGREES = 0.0;
    public static final double RED_COLLECTION_X = 24.0;
    public static final double RED_COLLECTION_Y = 48.0;
    public static final double RED_COLLECTION_HEADING_DEGREES = 0.0;
    public static final double RED_HIVE_X = 59.25;
    public static final double RED_HIVE_Y = 18.0;
    public static final double RED_HIVE_HEADING_DEGREES = 90.0;
    public static final double BLUE_START_X = 135.0;
    public static final double BLUE_START_Y = 72.0;
    public static final double BLUE_START_HEADING_DEGREES = 180.0;
    public static final double BLUE_COLLECTION_X = 120.0;
    public static final double BLUE_COLLECTION_Y = 96.0;
    public static final double BLUE_COLLECTION_HEADING_DEGREES = 180.0;
    public static final double BLUE_HIVE_X = 84.75;
    public static final double BLUE_HIVE_Y = 126.0;
    public static final double BLUE_HIVE_HEADING_DEGREES = 270.0;
    public static final double FIELD_CENTER_X = 72.0;
    public static final double FIELD_CENTER_Y = 72.0;
    public static final double AUTO_DEFAULT_INTAKE_POWER = 0.35;
    public static final double AUTO_MIN_INTAKE_POWER = 0.10;
    public static final double AUTO_MAX_INTAKE_POWER = 0.60;
    public static final double AUTO_INTAKE_POWER_STEP = 0.05;
    public static final double AUTO_DEFAULT_COLLECTION_SECONDS = 1.0;
    public static final double AUTO_MAX_COLLECTION_SECONDS = 3.0;
    public static final double AUTO_COLLECTION_TIME_STEP_SECONDS = 0.25;
    public static final double AUTO_PATH_TIMEOUT_SECONDS = 12.0;
    public static final double AUTO_PATH_HEADING_TOLERANCE_DEGREES = 15.0;
    // Ignore normal follower acceleration/startup. A stall requires both Pinpoint AND
    // all four drive encoders to show no motion while the drivetrain is commanded.
    public static final double AUTO_PATH_STALL_SECONDS = 4.0;
    public static final double AUTO_PATH_PROGRESS_INCHES = 0.25;
    public static final int AUTO_PATH_ENCODER_PROGRESS_TICKS = 8;
    public static final double AUTO_PATH_STALL_MIN_DRIVE_POWER = 0.15;
    public static final double AUTO_TOTAL_TIMEOUT_SECONDS = 29.0;
    public static final double AUTO_SHOOTER_SPINUP_SECONDS = 1.0;
    public static final double AUTO_SHOOT_SECONDS = 5.0;
    public static final double AUTO_FEED_POWER = 0.60;

    // TeleOp and mechanism controls.
    public static final double TELEOP_SLOW_MODE_SCALE = 0.35;
    public static final double TELEOP_STICK_DEADBAND = 0.05;
    public static final double TELEOP_PATH_DISTANCE_INCHES = 12.0;
    public static final double AUXILIARY_MAX_POWER = 1.0;
    public static final double TELEOP_AIM_TX_DEADBAND_DEGREES = 1.0;
    public static final double TELEOP_AIM_TURN_GAIN = 0.035;
    public static final double TELEOP_AIM_MAX_TURN = 0.35;
    public static final double TELEOP_TURRET_MAX_POWER = 0.25;
    public static final double TELEOP_TURRET_TX_GAIN = 0.012;
    public static final double TELEOP_TURRET_TX_DEADBAND_DEGREES = 0.8;
    public static final long TELEOP_LIMELIGHT_MAX_STALENESS_MS = 250;
    // Set to -1 if the turret turns away from the target during the first raised-robot test.
    public static final double TELEOP_TURRET_DIRECTION = 1.0;
    // Initial shooter curve: calibrate these points on the robot with the actual game piece.
    public static final double TELEOP_SHOT_NEAR_DISTANCE_INCHES = 12.0;
    public static final double TELEOP_SHOT_FAR_DISTANCE_INCHES = 60.0;
    public static final double TELEOP_SHOT_NEAR_POWER = 0.45;
    public static final double TELEOP_SHOT_FAR_POWER = 0.80;
    public static final double TELEOP_SHOT_MAX_POWER = 0.85;
    public static final double MOTOR_FINDER_DEFAULT_POWER = 0.25;
    public static final double MOTOR_FINDER_POWER_STEP = 0.05;
    public static final double MOTOR_FINDER_MAX_POWER = 1.0;

    // Safe practice paths and checks.
    public static final double FIELD_LOOP_LEG_INCHES = 8.0;
    public static final double STRAIGHT_LINE_TEST_DISTANCE_INCHES = 12.0;
    public static final double LOCAL_TEST_START_X = 0.0;
    public static final double LOCAL_TEST_START_Y = 0.0;
    public static final double LOCAL_TEST_START_HEADING_DEGREES = 0.0;

    /** Return a fresh a`rray so callers cannot change the central hardware-name list. */
    public static String[] auxiliaryMotorNames() {
        return new String[] {
                LAUNCHER_MOTOR_1, LAUNCHER_MOTOR_2,
                INTAKE_MOTOR_1, INTAKE_MOTOR_2
        };
    }
}
