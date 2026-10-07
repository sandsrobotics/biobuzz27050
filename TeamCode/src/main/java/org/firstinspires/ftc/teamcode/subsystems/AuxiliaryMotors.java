package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Manual controls for the four non-drivetrain motors named in the motor finder OpMode. */
public final class AuxiliaryMotors {
    /** Full motor range; use only after checking each mechanism's direction and travel limits. */
    public static final double MAX_POWER = 1.0;

    private static final String[] MOTOR_NAMES = {"motor0B", "motor1B", "motor2B", "motor3B"};
    private final DcMotor[] motors = new DcMotor[MOTOR_NAMES.length];

    public AuxiliaryMotors(HardwareMap hardwareMap) {
        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            motors[i] = hardwareMap.get(DcMotor.class, MOTOR_NAMES[i]);
            motors[i].setPower(0.0);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    /** Apply independent signed commands in the range [-1, 1], capped for initial bring-up. */
    public void setPowers(double motor0, double motor1, double motor2, double motor3) {
        double[] requested = {motor0, motor1, motor2, motor3};
        for (int i = 0; i < motors.length; i++) {
            motors[i].setPower(Math.max(-MAX_POWER, Math.min(MAX_POWER, requested[i])));
        }
    }

    public void stop() {
        setPowers(0.0, 0.0, 0.0, 0.0);
    }
}
