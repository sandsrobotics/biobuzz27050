package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Blue-side field route using the provided nominal Pedro coordinates. */
@Autonomous(name = "BioBuzz Auto: Blue", group = "BioBuzz Auto")
public final class BioBuzzBlueAuto extends BioBuzzFieldAutoBase {
    @Override protected Pose startPose() { return poses.of(135, 72, 180); }
    @Override protected Pose collectionPose() { return poses.of(120, 96, 180); }
    // Approx. 54 in from the blue HIVE pivot, facing -Y toward the rear-cell lane.
    @Override protected Pose hiveShotPose() { return poses.of(84.75, 126.0, 270); }
    @Override protected String allianceName() { return "Blue"; }
}
