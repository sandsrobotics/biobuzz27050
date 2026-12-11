package org.firstinspires.ftc.teamcode.opmodes.auto.route;

import java.util.Collections;
import java.util.List;

/**
 * One thing the robot does: either DRIVE along a chain of legs, or WAIT in place for a time.
 * Steps are immutable and are created by {@link Route.Builder}, which also fills in where each one
 * starts and ends and roughly how long it takes.
 */
public final class Step {
    public final String name;
    /** Mechanism flags from {@link Mech} that are active for the whole step. */
    public final int mech;
    /** DRIVE steps only; empty for waits. */
    public final List<Leg> legs;
    /** WAIT steps only. */
    public final double waitSeconds;
    /**
     * DRIVE steps: how close (inches) to the final point the robot must get before the NEXT step may
     * start. 0 = wait until the path has completely finished and the robot has settled.
     */
    public final double handoffInches;

    // Planned start and end of the step, red frame. Used for the time guard and the dashboard.
    public final double startX, startY, startHeadingDeg;
    public final double endX, endY, endHeadingDeg;
    /** Planned duration in seconds (drive time model, or the wait). */
    public final double estimateSeconds;

    Step(String name, int mech, List<Leg> legs, double waitSeconds, double handoffInches,
         double startX, double startY, double startHeadingDeg,
         double endX, double endY, double endHeadingDeg, double estimateSeconds) {
        this.name = name;
        this.mech = mech;
        this.legs = Collections.unmodifiableList(legs);
        this.waitSeconds = waitSeconds;
        this.handoffInches = handoffInches;
        this.startX = startX;
        this.startY = startY;
        this.startHeadingDeg = startHeadingDeg;
        this.endX = endX;
        this.endY = endY;
        this.endHeadingDeg = endHeadingDeg;
        this.estimateSeconds = estimateSeconds;
    }

    public boolean isDrive() { return !legs.isEmpty(); }
}
