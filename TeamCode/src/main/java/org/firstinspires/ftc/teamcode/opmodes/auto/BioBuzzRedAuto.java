package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Red-side field route using the provided nominal Pedro coordinates. */
@Autonomous(name = "BioBuzz Auto: Red", group = "BioBuzz Auto")
public final class BioBuzzRedAuto extends BioBuzzFieldAutoBase {
    @Override protected Pose startPose() { return poses.of(9, 72, 0); }
    @Override protected Pose collectionPose() { return poses.of(24, 48, 0); }
    // Approx. 54 in from the red HIVE pivot, facing +Y toward the audience-side cell lane.
    @Override protected Pose hiveShotPose() { return poses.of(59.25, 18.0, 90); }
    @Override protected String allianceName() { return "Red"; }
}
