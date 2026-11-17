package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.RobotConfig;

/** Power commands and encoder RPM readings for the launcher motors. */
public final class LauncherSpeed {
    private LauncherSpeed() { }

    public static void configure(DcMotorEx motor) {
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Open-loop power control avoids relying on unconfigured hub velocity PIDF values.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
    }

    /** Set signed launcher power as a fraction of the configured power range. */
    public static void setFraction(DcMotorEx motor, double fraction) {
        double clipped = Math.max(-RobotConfig.AUXILIARY_MAX_POWER,
                Math.min(RobotConfig.AUXILIARY_MAX_POWER, fraction));
        motor.setPower(clipped);
    }

    public static double getRpm(DcMotorEx motor) {
        double ticksPerRevolution = motor.getMotorType().getTicksPerRev();
        if (ticksPerRevolution <= 0.0) return 0.0;
        return motor.getVelocity() * 60.0 / ticksPerRevolution;
    }
}
