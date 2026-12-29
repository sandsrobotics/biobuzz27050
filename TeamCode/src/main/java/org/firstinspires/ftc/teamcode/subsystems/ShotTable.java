package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;

import java.util.Arrays;
import java.util.Comparator;

/**
 * Flywheel RPM from floor distance (inches) to the UP HIVE CELL, by linear interpolation.
 * THE ONLY SOURCE of shot speed: autonomous, TeleOp and the tests all call rpm().
 * The points are in config/ShotConfig.POINTS (add one line there to add a measured point).
 * No FTC imports, so it runs in laptop tests.
 */
public final class ShotTable {
    private ShotTable() { }

    private static final double[][] TABLE = sorted(ShotConfig.POINTS);

    private static double[][] sorted(double[][] points) {
        double[][] copy = new double[points.length][];
        for (int i = 0; i < points.length; i++) copy[i] = points[i].clone();
        Arrays.sort(copy, Comparator.comparingDouble(row -> row[0]));
        return copy;
    }

    /**
     * RPM for a distance: a straight line through the table points. Between points it follows that segment;
     * outside the table it keeps going along the first / last segment's line (with only two points, one line
     * through both is used at every distance).
     */
    public static double rpm(double distance) {
        if (!Double.isFinite(distance) || TABLE.length == 0) return 0.0;
        if (TABLE.length == 1) return TABLE[0][1];
        int i = 1;
        while (i < TABLE.length - 1 && distance > TABLE[i][0]) i++;
        double span = TABLE[i][0] - TABLE[i - 1][0];
        if (span <= 0) return TABLE[i][1];
        double f = (distance - TABLE[i - 1][0]) / span;
        return Math.max(0.0, TABLE[i - 1][1] + f * (TABLE[i][1] - TABLE[i - 1][1]));
    }

    /** True if the robot is on the rear half, so it would be shooting the rear CELL. */
    public static boolean rearHalf(double y) {
        return y > FieldConfig.CENTER;
    }

    /**
     * Floor distance from the robot to a CELL of the HIVE on its own half of the field, with the
     * cell named by its real position: rearCell = the one away from the audience (y above centre).
     */
    public static double distanceToCell(double x, double y, boolean rearCell) {
        double hiveX = x < FieldConfig.CENTER ? FieldConfig.RED_HIVE_X : FieldConfig.BLUE_HIVE_X;
        double cellY = rearCell ? FieldConfig.FAR_CELL_Y : FieldConfig.NEAR_CELL_Y;
        return Math.hypot(x - hiveX, y - cellY);
    }

    /** Distance for an alliance's own near/far cell (blue is the red layout rotated 180 degrees). */
    public static double distanceToCell(boolean blue, boolean far, double x, double y) {
        double[] c = FieldConfig.cell(blue, far);
        return Math.hypot(x - c[0], y - c[1]);
    }
}
