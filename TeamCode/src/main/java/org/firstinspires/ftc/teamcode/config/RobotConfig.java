package org.firstinspires.ftc.teamcode.config;

/**
 * HARDWARE: device names (as in the Driver Station configuration) and motor directions.
 * Pedro's drive and Pinpoint setup is in pedro/Constants. Flower pickup servos: FlowerArmConfig. Camera: VisionConfig.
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

    // ---- intake / feeder pair: exact motor roles from TwoBallSpinTest. ----------------------
    // MOTOR_IN is motor3B/FORWARD; MOTOR_TRANS is motor2B/REVERSE. Both positive commands move
    // balls toward the launcher because the motors face opposite directions on the mechanism.
    public static final String INTAKE_MOTOR_1 = "motor3B";       // TwoBallSpinTest.MOTOR_IN
    public static final String INTAKE_MOTOR_2 = "motor2B";       // TwoBallSpinTest.MOTOR_TRANS
    public static final boolean INTAKE_1_REVERSED = false;
    public static final boolean INTAKE_2_REVERSED = true;
    public static final double INTAKE_TICKS_PER_REV = 145.1;

    // ---- sensors and servo used by the Two Ball Spin color diverter -------------------------
    public static final String COLOR_SENSOR_TOP = "color1";
    public static final String COLOR_SENSOR_BOTTOM = "color2";
    public static final String WEBCAM = "camera";
    public static final String COLOR_SORTER_SERVO = "servo0";

    // ---- goBILDA RGB Indicator Lights (3118-0808-0002), PWM so configured as SERVOS ----------
    public static final String LEFT_LED = "servo4B";
    public static final String RIGHT_LED = "servo1";

    // ---- sensors ----
    /** Driver Station 2026 BioBuzz hardware config: goBILDA Pinpoint on Control Hub I2C port 2. */
    public static final String PINPOINT = "odo";
    public static final String LIMELIGHT = "limelight";
    public static final double TELEOP_STICK_DEADBAND = 0.05;
}
