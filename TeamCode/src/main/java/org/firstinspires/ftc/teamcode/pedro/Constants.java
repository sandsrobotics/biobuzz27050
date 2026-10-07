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

/** Central PedroPathing hardware and follower configuration for the BioBuzz robot. */
public final class Constants {
    private Constants() { }

    /** Motor names and directions provided by the Mecanum Tuner. */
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


    /**
     * Pinpoint configuration provided by the tuner. Confirm the pod model and validate the
     * zero offsets against the actual mounting geometry before autonomous movement.
     */
    public static final PinpointConfig LOCALIZER_CONFIG = new PinpointConfig(c -> {
        c.name.set("odo");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(-3.75);
        c.yPodOffset.set(0.125);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    /** Foresight gains carried over as a provisional baseline, not final robot tuning. */
    public static final ForesightConfig FORESIGHT_CONFIG = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.8306187776190057);
                Controller secondaryTranslationalForward = Controller.proportional(0.30689144378772193);
                Controller primaryTranslationalLateral = Controller.proportional(0.45300914286766963);
                Controller secondaryTranslationalLateral = Controller.proportional(0.16737477366237244);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.02524728542955031));
                c.brake.set(Controller.proportionalFeedforward(0.021460192615117762));

                c.headingFeedback.set(Controller.proportional(2.963376493900179));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.02816165831068919, 0.011413747174135078));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0648118294672404, 0.05794441811551974));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0037506639394725475, 0.003683926504587542));

                c.maxAchievableForwardVelocity.set(40.24364375441296);
                c.maxAchievableStrafeVelocity.set(33.2339466116786);
                c.naturalForwardDeceleration.set(23.84485467241273);
                c.naturalStrafeDeceleration.set(41.45033319928899);
            }
    );

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, LOCALIZER_CONFIG),
                new Mecanum(hardwareMap, DRIVETRAIN_CONFIG),
                new Foresight(FORESIGHT_CONFIG)
        );
    }
}
