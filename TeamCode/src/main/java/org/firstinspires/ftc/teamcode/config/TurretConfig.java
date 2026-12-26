package org.firstinspires.ftc.teamcode.config;

/**
 * THE TURRET (positional servos, covers only the FRONT 180 degrees: -90 right .. +90 left).
 * Raised-robot setup order: 1) centre by hand, 2) flip DIRECTION if it turns the wrong way,
 * 3) command 45 deg and fix DEGREES_PER_FULL_TRAVEL, 4) only then set USE_SERVO1 = true.
 */
public final class TurretConfig {
    private TurretConfig() { }

    public static final String SERVO0 = "servo0";
    public static final String SERVO1 = "servo1";
    public static final boolean USE_SERVO1 = false;            // turn on after steps 1-3
    public static final boolean SERVO1_MIRRORED = true;         // flip if the two servos fight
    public static final double CENTER_POSITION = 0.5;           // servo position that points straight ahead
    public static final double DIRECTION = 1.0;                 // -1.0 if it turns away from the target
    public static final double DEGREES_PER_FULL_TRAVEL = 355.0; // servo travel / gear ratio (GUESS)
    public static final double LIMIT_DEGREES = 90.0;            // soft limit each way (front 180 only)
    /** How fast the turret really turns, for the "is it there yet" estimate (GUESS). */
    public static final double SLEW_DEGREES_PER_SECOND = 360.0;
    /** TeleOp D-pad trim step. */
    public static final double TRIM_STEP_DEGREES = 1.0;
    public static final double TRIM_LIMIT_DEGREES = 10.0;
}
