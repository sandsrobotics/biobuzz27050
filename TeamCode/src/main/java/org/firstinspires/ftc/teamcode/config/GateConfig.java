package org.firstinspires.ftc.teamcode.config;

/**
 * THE TWO GATE SERVOS that keep the balls from flying out. Closed while driving and collecting,
 * open only while shooting. The names and the four positions are copied from the Two Ball Spin test.
 */
public final class GateConfig {
    private GateConfig() { }
    public static final boolean USE_GATES = true;           // false = ignore the gates completely
    public static final String RIGHT_SERVO = "servo3";
    public static final String LEFT_SERVO = "servo2";
    public static final double RIGHT_OPEN = 0.522, RIGHT_CLOSED = 0.300;
    public static final double LEFT_OPEN = 0.226, LEFT_CLOSED = 0.442;
    /** Time for the gates to swing open or shut. Until then the rollers don't push balls at them (GUESS: measure it with the TEST SUITE "Gates"). */
    public static final double OPEN_SECONDS = 0.5;
    /** true = also open while collecting (set this if a closed gate stops balls getting in). */
    public static final boolean OPEN_WHILE_INTAKING = false;
}
