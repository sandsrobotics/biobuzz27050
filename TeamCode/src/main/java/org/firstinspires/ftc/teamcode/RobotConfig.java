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
    // Change to -1.0 to reverse both launcher motors; +1.0 is the normal direction.
    public static final double LAUNCHER_DIRECTION_SIGN = 1.0;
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

    // ---------------------------------------------------------------------------------------------
    // Autonomous (BioBuzz route). The route itself lives in opmodes/auto/route/BioBuzzRoute.java.
    // ---------------------------------------------------------------------------------------------

    // Safety limits.
    public static final double AUTO_PATH_TIMEOUT_SECONDS = 12.0;   // one drive step may not take longer
    public static final double AUTO_TOTAL_TIMEOUT_SECONDS = 29.0;  // hard stop inside the 30 s auto

    // Drive limits used by the AUTO ONLY (TeleOp and the tuners keep 60 / 35 / 45 from pedro/Constants).
    // The tuned strafe top speed is 61.8 in/s, so a 60 in/s cap leaves the heading and position
    // controllers no spare motor power on sideways legs; they saturate and the robot jitters.
    // 45 in/s keeps roughly 25% headroom. Raise these together in small steps (5 in/s) if the robot
    // drives cleanly and the time guard is skipping blocks you want.
    public static final double AUTO_MAX_VELOCITY = 45.0;      // in/s
    public static final double AUTO_MAX_ACCELERATION = 30.0;  // in/s^2
    public static final double AUTO_MAX_DECELERATION = 35.0;  // in/s^2

    // Mechanisms during the auto.
    public static final double AUTO_DEFAULT_INTAKE_POWER = 0.35;
    public static final double AUTO_FEED_POWER = 0.60;
    public static final double AUTO_SHOOTER_SPINUP_SECONDS = 1.0;
    // Feeding waits until both launcher motors reach this fraction of the target RPM, so a cold
    // launcher does not fire weak shots. If it never gets there, feed anyway after this long.
    public static final double AUTO_LAUNCHER_READY_FRACTION = 0.90;
    public static final double AUTO_FEED_MAX_WAIT_SECONDS = 2.0;
    public static final double AUTO_LAUNCHER_POLL_SECONDS = 0.1;   // how often the RPM is read while waiting
    // Intake power while "placing" a flower. There is no placement motor yet, so the robot just waits.
    // Use a negative value here if placement is done by reversing the intake.
    public static final double AUTO_PLACEMENT_INTAKE_POWER = 0.0;
    // Launcher RPM targets follow the robot's distance to the goal; snapping them to this step means
    // the motors are only re-commanded when the target really changes (fewer hub writes per loop).
    public static final double AUTO_LAUNCHER_RPM_STEP = 50.0;

    // Driver Station / Panels telemetry refresh. Telemetry is the slowest thing in the loop, so it is
    // sent a few times a second instead of every pass.
    public static final double AUTO_TELEMETRY_PERIOD_SECONDS = 0.2;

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
    // Keep the existing autonomous curve separate from the teleop distances and targets.
    public static final double AUTO_SHOT_NEAR_DISTANCE_INCHES = 12.0;
    public static final double AUTO_SHOT_FAR_DISTANCE_INCHES = 60.0;
    public static final double AUTO_SHOT_NEAR_RPM = 2700.0;
    public static final double AUTO_SHOT_FAR_RPM = 4800.0;
    public static final double AUTO_SHOT_MAX_RPM = 5000.0;
    public static final double TELEOP_SHOT_NEAR_DISTANCE_INCHES = 12.0;
    public static final double TELEOP_SHOT_FAR_DISTANCE_INCHES = 55.0;
    public static final double TELEOP_SHOT_NEAR_RPM = 1650.0;
    public static final double TELEOP_SHOT_FAR_RPM = 1750.0;
    public static final double TELEOP_SHOT_MAX_RPM = 1750.0;
    public static final double TELEOP_TRANSFER_RPM = 1000.0;
    public static final double TELEOP_LAUNCHER_REVERSE_RPM = 1500.0;
    public static final double MOTOR_FINDER_DEFAULT_POWER = 0.25;
    public static final double MOTOR_FINDER_POWER_STEP = 0.05;
    public static final double MOTOR_FINDER_MAX_POWER = 1.0;
    public static final double INTAKE_TEST_DEFAULT_POWER = 1.00;
    public static final double INTAKE_TEST_POWER_STEP = 0.05;
    public static final double INTAKE_TEST_MAX_POWER = 1.00;

    // Safe practice paths and checks.
    public static final double FIELD_LOOP_LEG_INCHES = 8.0;
    public static final double STRAIGHT_LINE_TEST_DISTANCE_INCHES = 12.0;
    public static final double LOCAL_TEST_START_X = 0.0;
    public static final double LOCAL_TEST_START_Y = 0.0;
    public static final double LOCAL_TEST_START_HEADING_DEGREES = 0.0;

    /** Return a fresh array so callers cannot change the central hardware-name list. */
    public static String[] auxiliaryMotorNames() {
        return new String[] {
                LAUNCHER_MOTOR_1, LAUNCHER_MOTOR_2,
                INTAKE_MOTOR_1, INTAKE_MOTOR_2
        };
    }
}
