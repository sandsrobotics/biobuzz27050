package org.firstinspires.ftc.teamcode.config;

/**
 * HARDWARE: device names (as in the Driver Station configuration) and motor directions.
 * Pedro's drive and Pinpoint setup is in pedro/Constants. Turret servos: TurretConfig. Camera: VisionConfig.
 */
public final class RobotConfig {
    private RobotConfig() { }

    // ---- drive (mecanum) ----
    public static final String FRONT_LEFT_MOTOR = "motor0";
    public static final String FRONT_RIGHT_MOTOR = "motor1";
    public static final String BACK_LEFT_MOTOR = "motor2";
    public static final String BACK_RIGHT_MOTOR = "motor3";

    // ---- launcher: two flywheels. Set up like the original Two Ball Spin test (both FORWARD, 28 ticks/rev). ----
    public static final String LAUNCHER_MOTOR_1 = "motor0B";
    public static final String LAUNCHER_MOTOR_2 = "motor1B";
    public static final boolean LAUNCHER_1_REVERSED = false;
    public static final boolean LAUNCHER_2_REVERSED = false;
    public static final double LAUNCHER_TICKS_PER_REV = 28.0;

    // ---- intake / feeder pair (1150 RPM motors, 145.1 ticks/rev). As in the Two Ball Spin test, one of the two runs
    //      the opposite way round (here motor2B), so a positive command pulls balls in on both. ----
    public static final String INTAKE_MOTOR_1 = "motor2B";
    public static final String INTAKE_MOTOR_2 = "motor3B";
    public static final boolean INTAKE_1_REVERSED = true;
    public static final boolean INTAKE_2_REVERSED = false;
    public static final double INTAKE_TICKS_PER_REV = 145.1;

    // ---- sensors ----
    public static final String PINPOINT = "odo";
    public static final String LIMELIGHT = "limelight";
}
