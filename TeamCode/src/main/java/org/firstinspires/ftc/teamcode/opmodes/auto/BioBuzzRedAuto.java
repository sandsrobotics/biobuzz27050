package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RobotConfig;

/**
 * Red start: press the robot against the red (audience-left) wall and center it
 * over the field's middle seam (Y=72 in). Face into the field.
 */
@Autonomous(name = "BioBuzz Auto: Red", group = "BioBuzz Auto")
public final class BioBuzzRedAuto extends BioBuzzAutoBase {
    // Robot is 18 in wide: wall contact puts its center 9 in into the field.
    @Override protected Pose startPose() {
        return poses.of(RobotConfig.RED_START_X, RobotConfig.RED_START_Y,
                RobotConfig.RED_START_HEADING_DEGREES);
    }
    // Approach the red left Flower's bottom pollen exit from inside the field.
    @Override protected Pose pickupPose() {
        return poses.of(RobotConfig.RED_COLLECTION_X, RobotConfig.RED_COLLECTION_Y,
                RobotConfig.RED_COLLECTION_HEADING_DEGREES);
    }
    // Approx. 54 in from the red HIVE pivot, facing +Y toward the audience-side cell lane.
    @Override protected Pose hivePose() {
        return poses.of(RobotConfig.RED_HIVE_X, RobotConfig.RED_HIVE_Y,
                RobotConfig.RED_HIVE_HEADING_DEGREES);
    }
    @Override protected String alliance() { return "Red"; }
}
