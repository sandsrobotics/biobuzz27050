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
import org.firstinspires.ftc.teamcode.RobotConfig;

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
        c.xPodOffset.set(0.77558457382082);
        c.yPodOffset.set(-0.6094160230140987);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    /** Foresight values recorded from this robot's prior Pedro AutoTune (TeleOp and tuner speed caps). */
    public static final ForesightConfig FORESIGHT_CONFIG = foresight(60.0, 35.0, 45.0);

    /**
     * Same tuned Foresight values, but with the slower speed caps from {@link RobotConfig} so the
     * autonomous route keeps spare motor power for its heading and position corrections.
     */
    public static final ForesightConfig AUTO_FORESIGHT_CONFIG = foresight(
            RobotConfig.AUTO_MAX_VELOCITY,
            RobotConfig.AUTO_MAX_ACCELERATION,
            RobotConfig.AUTO_MAX_DECELERATION);

    /** The recorded AutoTune measurements; only the three motion caps differ between configs. */
    private static ForesightConfig foresight(double maxVelocity, double maxAcceleration,
                                             double maxDeceleration) {
        return new ForesightConfig(c -> {
            Controller primaryForward = Controller.proportional(0.2700634096035219);
            Controller secondaryForward = Controller.proportional(0.09978121362129358);
            Controller primaryStrafe = Controller.proportional(1.8848664172851113);
            Controller secondaryStrafe = Controller.proportional(0.6964077766286013);

            c.forwardTranslational.set(Controller.piecewise(secondaryForward)
                    .put(2.5, primaryForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryStrafe)
                    .put(2.5, primaryStrafe));
            c.coast.set(Controller.proportionalFeedforward(0.009532781279950622));
            c.brake.set(Controller.proportionalFeedforward(0.00810286408795803));
            c.headingFeedback.set(Controller.proportional(6.888986279488746));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(
                    0.05238218401060805, 0.006571389033228161));
            c.linearBrakeCoefficients.set(Matrix.diag(0.08167383157663453, 0.11921153780870264));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013993830534930764, 3.725465152997376E-4));
            c.maxAchievableForwardVelocity.set(79.94289256354337);
            c.maxAchievableStrafeVelocity.set(61.782452039412284);
            c.naturalForwardDeceleration.set(36.08066189407658);
            c.naturalStrafeDeceleration.set(207.02834921608405);
            c.maxVelocityConstraint.set(maxVelocity);
            c.maxAccelerationConstraint.set(maxAcceleration);
            c.maxDecelerationConstraint.set(maxDeceleration);
        });
    }

    /** Follower for TeleOp, tuners and practice routes (60 / 35 / 45 speed caps). */
    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, LOCALIZER_CONFIG),
                new Mecanum(hardwareMap, DRIVETRAIN_CONFIG),
                new Foresight(FORESIGHT_CONFIG)
        );
    }

    /** Follower for the competition autonomous: Pinpoint localization, slower auto speed caps. */
    public static Follower createForAuto(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, LOCALIZER_CONFIG),
                new Mecanum(hardwareMap, DRIVETRAIN_CONFIG),
                new Foresight(AUTO_FORESIGHT_CONFIG)
        );
    }

}
