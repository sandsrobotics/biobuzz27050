package org.firstinspires.ftc.teamcode.opmodes.auto.route;

/**
 * Red or Blue. The whole route is written ONCE in red coordinates; blue is the same route rotated
 * 180 degrees about the field center: (x, y, heading) becomes (144 - x, 144 - y, heading + 180).
 *
 * Because that rotation undoes itself, the same methods also convert a real field position back
 * into the red frame.
 */
public enum Alliance {
    RED(false, "Red"),
    BLUE(true, "Blue");

    public static final double FIELD_SIZE_INCHES = 144.0;

    private final boolean blue;
    private final String displayName;

    Alliance(boolean blue, String displayName) {
        this.blue = blue;
        this.displayName = displayName;
    }

    public String displayName() { return displayName; }

    public boolean isBlue() { return blue; }

    /** Red-frame x to real field x (or back). */
    public double x(double x) { return blue ? FIELD_SIZE_INCHES - x : x; }

    /** Red-frame y to real field y (or back). */
    public double y(double y) { return blue ? FIELD_SIZE_INCHES - y : y; }

    /** Red-frame heading to real field heading, in degrees [0, 360). */
    public double headingDeg(double redHeadingDeg) {
        double h = blue ? redHeadingDeg + 180.0 : redHeadingDeg;
        h %= 360.0;
        return h < 0.0 ? h + 360.0 : h;
    }
}
