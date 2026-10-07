package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Blue start: press the robot against the blue (audience-right) wall and center it
 * over the field's middle seam (Y=72 in). Face into the field.
 */
@Autonomous(name = "BioBuzz Auto: Blue", group = "BioBuzz Auto")
public final class BioBuzzBlueAuto extends BioBuzzFieldAutoBase {
    // Robot is 18 in wide: wall contact puts its center 9 in into the field.
    @Override protected Pose startPose() { return poses.of(135, 72, 180); }
    // Approach the blue right Flower's bottom pollen exit from inside the field.
    @Override protected Pose collectionPose() { return poses.of(120, 96, 180); }
    // Approx. 54 in from the blue HIVE pivot, facing -Y toward the rear-cell lane.
    @Override protected Pose hiveShotPose() { return poses.of(84.75, 126.0, 270); }
    @Override protected String allianceName() { return "Blue"; }
}
