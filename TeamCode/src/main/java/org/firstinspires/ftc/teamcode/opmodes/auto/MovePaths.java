package org.firstinspires.ftc.teamcode.opmodes.auto;

import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute.Move;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.config.FieldConfig;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

/** Turns a pure {@link Move} (red coordinates) into a Pedro Path for the given alliance. */
public final class MovePaths {
    private static final PoseFactory POSES = PoseFactory.degrees();

    private MovePaths() { }

    public static Pose pose(boolean blue, double[] p) {
        return POSES.of(FieldConfig.rotX(blue, p[0]), FieldConfig.rotY(blue, p[1]),
                FieldConfig.rotHeading(blue, p[2]));
    }

    /** A real field pose as {x, y, heading degrees} in the RED frame (the routes are written once, in red coordinates). */
    public static double[] redFrame(boolean blue, Pose p) {
        return new double[] {FieldConfig.rotX(blue, p.x()), FieldConfig.rotY(blue, p.y()),
                FieldConfig.rotHeading(blue, Math.toDegrees(p.heading()))};
    }

    private static Pose control(boolean blue, double x, double y) {
        return POSES.of(FieldConfig.rotX(blue, x), FieldConfig.rotY(blue, y), 0);
    }

    public static Path build(Move move, boolean blue) {
        Pose from = pose(blue, move.from);
        Pose to = pose(blue, move.to);
        Path path;
        switch (move.controls.length / 2) {
            case 0:
                path = line(from, to);
                break;
            case 1:
                path = curve(from, control(blue, move.controls[0], move.controls[1]), to);
                break;
            case 2:
                path = curve(from, control(blue, move.controls[0], move.controls[1]),
                        control(blue, move.controls[2], move.controls[3]), to);
                break;
            default:
                throw new IllegalArgumentException("Move '" + move.name + "' has more than 2 control points");
        }
        return move.headingDoneAt >= 1.0 ? path.linear(from, to) : path.linear(from, to, move.headingDoneAt);
    }
}
