package org.firstinspires.ftc.teamcode.opmodes.auto.route;

/**
 * One straight or curved piece of a drive step, in RED field coordinates (inches, degrees).
 *
 * A leg starts wherever the previous leg ended. There are four kinds, named for what the robot's
 * nose does while it drives:
 * <ul>
 *   <li>{@link #line} / {@link #curve}: the heading turns steadily from the previous leg's heading
 *       to this leg's heading as the robot drives along it.</li>
 *   <li>{@link #lineFacing} / {@link #curveFacing}: the robot keeps ONE heading the whole way.</li>
 * </ul>
 * A curve has a single control point (a quadratic Bezier): the path leaves the start heading toward
 * the control point and arrives at the end coming from it.
 */
public final class Leg {
    public final double x, y;                 // end point
    public final double controlX, controlY;   // curve control point (unused for lines)
    public final double headingDeg;           // heading at the end of the leg
    public final boolean curved;
    public final boolean holdHeading;         // true = keep headingDeg the whole leg

    private Leg(double x, double y, double controlX, double controlY, double headingDeg,
                boolean curved, boolean holdHeading) {
        this.x = x;
        this.y = y;
        this.controlX = controlX;
        this.controlY = controlY;
        this.headingDeg = headingDeg;
        this.curved = curved;
        this.holdHeading = holdHeading;
    }

    /** Straight line to (x, y), turning steadily to headingDeg on the way. */
    public static Leg line(double x, double y, double headingDeg) {
        return new Leg(x, y, 0.0, 0.0, headingDeg, false, false);
    }

    /** Straight line to (x, y) with the robot holding headingDeg the whole way. */
    public static Leg lineFacing(double x, double y, double headingDeg) {
        return new Leg(x, y, 0.0, 0.0, headingDeg, false, true);
    }

    /** Curve to (x, y) bending toward (controlX, controlY), turning steadily to headingDeg. */
    public static Leg curve(double controlX, double controlY, double x, double y, double headingDeg) {
        return new Leg(x, y, controlX, controlY, headingDeg, true, false);
    }

    /** Curve to (x, y) bending toward (controlX, controlY), holding headingDeg the whole way. */
    public static Leg curveFacing(double controlX, double controlY, double x, double y,
                                  double headingDeg) {
        return new Leg(x, y, controlX, controlY, headingDeg, true, true);
    }

    /** Length in inches of this leg when it starts at (startX, startY). */
    public double lengthFrom(double startX, double startY) {
        if (!curved) return Math.hypot(x - startX, y - startY);
        // Sample the quadratic Bezier; 24 pieces is accurate to well under an inch on this field.
        final int pieces = 24;
        double length = 0.0;
        double px = startX;
        double py = startY;
        for (int i = 1; i <= pieces; i++) {
            double t = i / (double) pieces;
            double u = 1.0 - t;
            double bx = u * u * startX + 2.0 * u * t * controlX + t * t * x;
            double by = u * u * startY + 2.0 * u * t * controlY + t * t * y;
            length += Math.hypot(bx - px, by - py);
            px = bx;
            py = by;
        }
        return length;
    }
}
