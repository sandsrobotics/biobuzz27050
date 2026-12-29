package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/** Converts the central robot settings into PedroPathing configuration objects. */
public final class Constants {
    private Constants() { }

    public static final MecanumConfig DRIVETRAIN_CONFIG = new MecanumConfig(c -> {
        c.frontLeftName.set(RobotConfig.FRONT_LEFT_MOTOR);
        c.frontRightName.set(RobotConfig.FRONT_RIGHT_MOTOR);
        c.backLeftName.set(RobotConfig.BACK_LEFT_MOTOR);
        c.backRightName.set(RobotConfig.BACK_RIGHT_MOTOR);
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.manualBrakeMode.set(true);
    });

    /** Pinpoint values recorded from this robot's prior localization AutoTune. */
    public static final PinpointConfig LOCALIZER_CONFIG = new PinpointConfig(c -> {
        c.name.set(RobotConfig.PINPOINT);
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(0.0);      // old: -3.5     (0, 0 = tracking centre is the middle of the robot)
        c.yPodOffset.set(0.0);      // old: -7.3125
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    /** Foresight values from the latest Pedro AutoTune (TeleOp and tuner speed caps). */
    public static final ForesightConfig FORESIGHT_CONFIG = foresight(60.0, 45.0);

    /** The recorded AutoTune measurements; match auto can supply separate motion constraints. */
    // No acceleration limit on purpose: Pedro targets (current speed + limit * loop time), which from rest is
    // too little power to overcome friction, so follow() never gets the robot moving.
    private static ForesightConfig foresight(double maxVelocity, double maxDeceleration) {
        return new ForesightConfig(c -> {
            Controller primaryForward = Controller.proportional(0.44181753842991406);
            Controller secondaryForward = Controller.proportional(0.16323977486779992);
            Controller primaryStrafe = Controller.proportional(0.8864491483393094);
            Controller secondaryStrafe = Controller.proportional(0.3275192739538933);

            c.forwardTranslational.set(Controller.piecewise(secondaryForward)
                    .put(2.5, primaryForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryStrafe)
                    .put(2.5, primaryStrafe));
            c.coast.set(Controller.proportionalFeedforward(0.012857820565212444));
            c.brake.set(Controller.proportionalFeedforward(0.010929147480430577));
            c.headingFeedback.set(Controller.proportional(7.328444088216524));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(
                    0.05069942503980778, 0.0076424123538499505));
            c.linearBrakeCoefficients.set(Matrix.diag(0.12414098118909028, 0.028374803971796765));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0017041670026500218, 0.0030494271175791282));
            c.maxAchievableForwardVelocity.set(64.13054254837326);
            c.maxAchievableStrafeVelocity.set(50.246988278328956);
            c.naturalForwardDeceleration.set(24.7456888162842);
            c.naturalStrafeDeceleration.set(73.63287947301117);
            c.maxVelocityConstraint.set(maxVelocity);
            c.maxDecelerationConstraint.set(maxDeceleration);
        });
    }

    /** Follower for TeleOp, tuners and practice routes (speed cap 60, deceleration cap 45). */
    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, LOCALIZER_CONFIG),
                new Mecanum(hardwareMap, DRIVETRAIN_CONFIG),
                new Foresight(FORESIGHT_CONFIG)
        );
    }

    /** Follower with explicit speed caps (used by the match auto: values come from config/AutoConfig). */
    public static Follower createWithCaps(HardwareMap hardwareMap, double maxVelocity, double maxDeceleration) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, LOCALIZER_CONFIG),
                new Mecanum(hardwareMap, DRIVETRAIN_CONFIG),
                new Foresight(foresight(maxVelocity, maxDeceleration))
        );
    }

}
