package org.firstinspires.ftc.teamcode.opmodes.auto.route;

/**
 * What the mechanisms should be doing during a step. Combine flags with {@code |},
 * e.g. {@code LAUNCH | FEED} = spin the launcher and feed it.
 */
public final class Mech {
    private Mech() { }

    public static final int NONE = 0;
    /** Intake rollers on. */
    public static final int INTAKE = 1;
    /** Launcher pair spinning at the distance-based shot RPM. */
    public static final int LAUNCH = 2;
    /** Feed rollers on once the launcher has had time to spin up. */
    public static final int FEED = 4;
    /** Flower placement (see RobotConfig.AUTO_PLACEMENT_INTAKE_POWER). */
    public static final int PLACE = 8;
}
