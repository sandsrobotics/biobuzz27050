package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.RobotConfig;

/** RPM commands and encoder RPM readings for launcher motors. */
public final class LauncherSpeed {
    private LauncherSpeed() { }

    public static void configure(DcMotorEx motor) {
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocity(0.0);
    }

    /** Set signed shaft speed in RPM, converted to the encoder ticks-per-second SDK units. */
    public static void setRpm(DcMotorEx motor, double rpm) {
        double ticksPerRevolution = motor.getMotorType().getTicksPerRev();
        if (ticksPerRevolution <= 0.0) {
            motor.setVelocity(0.0);
            return;
        }
        motor.setVelocity(rpm * ticksPerRevolution / 60.0);
    }

    /** Interpolate the configured launcher target RPM from distance to the goal. */
    public static double targetRpmForDistance(double distanceInches) {
        double span = RobotConfig.AUTO_SHOT_FAR_DISTANCE_INCHES
                - RobotConfig.AUTO_SHOT_NEAR_DISTANCE_INCHES;
        if (span <= 0.0) return RobotConfig.AUTO_SHOT_NEAR_RPM;
        double fraction = (distanceInches - RobotConfig.AUTO_SHOT_NEAR_DISTANCE_INCHES) / span;
        fraction = Math.max(0.0, Math.min(1.0, fraction));
        double rpm = RobotConfig.AUTO_SHOT_NEAR_RPM
                + fraction * (RobotConfig.AUTO_SHOT_FAR_RPM - RobotConfig.AUTO_SHOT_NEAR_RPM);
        return Math.max(0.0, Math.min(RobotConfig.AUTO_SHOT_MAX_RPM, rpm));
    }

    /** TeleOp curve: 1650 RPM nearby, increasing to 1750 RPM at the far-corner range. */
    public static double targetTeleOpRpmForDistance(double distanceInches) {
        double span = RobotConfig.TELEOP_SHOT_FAR_DISTANCE_INCHES
                - RobotConfig.TELEOP_SHOT_NEAR_DISTANCE_INCHES;
        if (span <= 0.0) return RobotConfig.TELEOP_SHOT_NEAR_RPM;
        double fraction = (distanceInches - RobotConfig.TELEOP_SHOT_NEAR_DISTANCE_INCHES) / span;
        fraction = Math.max(0.0, Math.min(1.0, fraction));
        double rpm = RobotConfig.TELEOP_SHOT_NEAR_RPM
                + fraction * (RobotConfig.TELEOP_SHOT_FAR_RPM - RobotConfig.TELEOP_SHOT_NEAR_RPM);
        return Math.max(0.0, Math.min(RobotConfig.TELEOP_SHOT_MAX_RPM, rpm));
    }

    public static double getRpm(DcMotorEx motor) {
        double ticksPerRevolution = motor.getMotorType().getTicksPerRev();
        if (ticksPerRevolution <= 0.0) return 0.0;
        return motor.getVelocity() * 60.0 / ticksPerRevolution;
    }
}
