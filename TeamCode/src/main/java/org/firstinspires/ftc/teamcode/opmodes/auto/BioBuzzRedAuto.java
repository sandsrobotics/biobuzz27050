package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Red start: press the robot against the red (audience-left) wall and center it
 * over the field's middle seam (Y=72 in). Face into the field.
 */
@Autonomous(name = "BioBuzz Auto: Red", group = "BioBuzz Auto")
public final class BioBuzzRedAuto extends BioBuzzFieldAutoBase {
    // Robot is 18 in wide: wall contact puts its center 9 in into the field.
    @Override protected Pose startPose() { return poses.of(9, 72, 0); }
    // Approach the red left Flower's bottom pollen exit from inside the field.
    @Override protected Pose collectionPose() { return poses.of(24, 48, 0); }
    // Approx. 54 in from the red HIVE pivot, facing +Y toward the audience-side cell lane.
    @Override protected Pose hiveShotPose() { return poses.of(59.25, 18.0, 90); }
    @Override protected String allianceName() { return "Red"; }
}
