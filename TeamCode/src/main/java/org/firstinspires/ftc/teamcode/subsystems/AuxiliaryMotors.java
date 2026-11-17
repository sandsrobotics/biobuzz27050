package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConfig;

/** Manual controls for the four non-drivetrain motors named in the motor finder OpMode. */
public final class AuxiliaryMotors {
    private final String[] motorNames = RobotConfig.auxiliaryMotorNames();
    private final DcMotor[] motors = new DcMotor[motorNames.length];

    public AuxiliaryMotors(HardwareMap hardwareMap) {
        for (int i = 0; i < motorNames.length; i++) {
            motors[i] = hardwareMap.get(DcMotor.class, motorNames[i]);
            motors[i].setPower(0.0);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    /** Apply independent signed commands in the range [-1, 1], capped for initial bring-up. */
    public void setPowers(double motor0, double motor1, double motor2, double motor3) {
        double[] requested = {motor0, motor1, motor2, motor3};
        for (int i = 0; i < motors.length; i++) {
            motors[i].setPower(Math.max(-RobotConfig.AUXILIARY_MAX_POWER,
                    Math.min(RobotConfig.AUXILIARY_MAX_POWER, requested[i])));
        }
    }

    /** Run both launch motors together and both intake motors together. */
    public void setMechanismPowers(double launcherPower, double intakePower) {
        setPowers(launcherPower, launcherPower, intakePower, intakePower);
    }

    public void stop() {
        setPowers(0.0, 0.0, 0.0, 0.0);
    }

    /** Actual motor output readback in launcher1/launcher2/intake1/intake2 order. */
    public String powerSummary() {
        return String.format("%.2f / %.2f / %.2f / %.2f", motors[0].getPower(), motors[1].getPower(),
                motors[2].getPower(), motors[3].getPower());
    }
}
