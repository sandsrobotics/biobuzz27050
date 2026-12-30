package org.firstinspires.ftc.teamcode.config;

/** The two POLLEN range sensors and the colors of the two RGB lights that report them. */
public final class PollenSensorConfig {
    private PollenSensorConfig() { }

    /** TOP sensor (color1, 1st ball, near the launcher) sees a ball when closer than this. */
    public static final double TOP_DETECT_CM = 3.0;
    /** BOTTOM sensor (color2, 4th ball, near the intake) sees a ball when closer than this. */
    public static final double BOTTOM_DETECT_CM = 3.6;

    // goBILDA RGB light: the servo position picks the color.
    public static final double LED_OFF = 0.0;
    public static final double LED_YELLOW = 0.388;
    public static final double LED_GREEN = 0.500;
}
