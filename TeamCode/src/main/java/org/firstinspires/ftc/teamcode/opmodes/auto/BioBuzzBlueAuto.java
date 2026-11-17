package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RobotConfig;

/**
 * Blue start: press the robot against the blue (audience-right) wall and center it
 * over the field's middle seam (Y=72 in). Face into the field.
 */
@Autonomous(name = "BioBuzz Auto: Blue", group = "BioBuzz Auto")
public final class BioBuzzBlueAuto extends BioBuzzAutoBase {
    // Robot is 18 in wide: wall contact puts its center 9 in into the field.
    @Override protected Pose startPose() {
        return poses.of(RobotConfig.BLUE_START_X, RobotConfig.BLUE_START_Y,
                RobotConfig.BLUE_START_HEADING_DEGREES);
    }
    // Approach the blue right Flower's bottom pollen exit from inside the field.
    @Override protected Pose pickupPose() {
        return poses.of(RobotConfig.BLUE_COLLECTION_X, RobotConfig.BLUE_COLLECTION_Y,
                RobotConfig.BLUE_COLLECTION_HEADING_DEGREES);
    }
    // Approx. 54 in from the blue HIVE pivot, facing -Y toward the rear-cell lane.
    @Override protected Pose hivePose() {
        return poses.of(RobotConfig.BLUE_HIVE_X, RobotConfig.BLUE_HIVE_Y,
                RobotConfig.BLUE_HIVE_HEADING_DEGREES);
    }
    @Override protected String alliance() { return "Blue"; }
}
