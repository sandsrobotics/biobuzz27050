package org.firstinspires.ftc.teamcode.opmodes.auto.run;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.opmodes.auto.route.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.Leg;

import java.util.ArrayList;
import java.util.List;

/**
 * Turns a list of red-frame {@link Leg}s into ONE Pedro path for the given alliance. Several legs
 * become a single chained path, so the robot flows through the joints instead of stopping.
 * This is the only place the route's numbers are handed to Pedro.
 */
final class PathBuilder {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Alliance alliance;

    PathBuilder(Alliance alliance) {
        this.alliance = alliance;
    }

    /** A pose in real field coordinates from red-frame numbers. */
    Pose pose(double redX, double redY, double redHeadingDeg) {
        return poses.of(alliance.x(redX), alliance.y(redY), alliance.headingDeg(redHeadingDeg));
    }

    /** The path that starts at {@code from} (real field pose) and drives every leg in order. */
    Path build(Pose from, List<Leg> legs) {
        List<Path> segments = new ArrayList<>();
        Pose previous = from;
        for (Leg leg : legs) {
            Pose end = pose(leg.x, leg.y, leg.headingDeg);
            // A "facing" leg holds its own heading from its first inch, so its start pose carries it.
            Pose start = leg.holdHeading
                    ? poses.of(previous.x(), previous.y(), alliance.headingDeg(leg.headingDeg))
                    : previous;
            segments.add(segment(start, end, leg));
            previous = end;
        }
        return segments.size() == 1 ? segments.get(0) : Paths.path(segments.toArray(new Path[0]));
    }

    private Path segment(Pose start, Pose end, Leg leg) {
        if (leg.curved) {
            Pose control = poses.of(alliance.x(leg.controlX), alliance.y(leg.controlY), 0.0);
            return Paths.curve(start, control, end).linear(start, end);
        }
        return Paths.line(start, end).linear(start, end);
    }
}
