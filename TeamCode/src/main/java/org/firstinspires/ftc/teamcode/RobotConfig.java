package org.firstinspires.ftc.teamcode;

/**
 * Names from the Robot Configuration on the Driver Hub.
 * Change these strings when the configured device names change; the names must match exactly.
 */
public final class RobotConfig {
    private RobotConfig() { }

    /** Robot Configuration profile saved on the Driver Station. */
    public static final String DRIVER_STATION_CONFIGURATION = "2025_LK_SpinTake";

    /** Control Hub motor-port HardwareMap names. Confirm which physical wheel each port drives. */
    public static final String FRONT_LEFT_MOTOR = "motor0";
    public static final String FRONT_RIGHT_MOTOR = "motor1";
    public static final String BACK_LEFT_MOTOR = "motor2";
    public static final String BACK_RIGHT_MOTOR = "motor3";

    /** Device names configured for I2C peripherals. */
    public static final String COLOR_SENSOR = "color";
    public static final String PINPOINT = "odo";
}
