package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * The intake / feeder pair, set up like the original Two Ball Spin test: BRAKE, RUN_USING_ENCODER,
 * directions from RobotConfig. A positive command always pulls balls IN toward the launcher.
 *  - collecting: set(power, 0)
 *  - feeding the launcher at a steady speed: set(0, rpm)
 */
public final class Intake {
    private final DcMotorEx motor1;
    private final DcMotorEx motor2;
    private double lastPower = Double.NaN;      // skip hub writes when nothing changed
    private double lastFeedRpm = Double.NaN;
    private double rpm1, rpm2;

    public Intake(HardwareMap hardwareMap) {
        motor1 = setUp(hardwareMap.get(DcMotorEx.class, RobotConfig.INTAKE_MOTOR_1), RobotConfig.INTAKE_1_REVERSED);
        motor2 = setUp(hardwareMap.get(DcMotorEx.class, RobotConfig.INTAKE_MOTOR_2), RobotConfig.INTAKE_2_REVERSED);
    }

    private static DcMotorEx setUp(DcMotorEx motor, boolean reversed) {
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPower(0.0);
        return motor;
    }

    /** collectPower: -1..1, used when feedRpm is 0. feedRpm: steady feeding speed while shooting. */
    public void set(double collectPower, double feedRpm) {
        if (feedRpm != 0.0) {
            if (feedRpm != lastFeedRpm) {
                motor1.setVelocity(feedRpm * RobotConfig.INTAKE_TICKS_PER_REV / 60.0);
                motor2.setVelocity(feedRpm * RobotConfig.INTAKE_TICKS_PER_REV / 60.0);
            }
            lastFeedRpm = feedRpm;
            lastPower = Double.NaN;
            return;
        }
        if (collectPower != lastPower || lastFeedRpm != 0.0) {
            motor1.setPower(collectPower);
            motor2.setPower(collectPower);
        }
        lastPower = collectPower;
        lastFeedRpm = 0.0;
    }

    /** Once per loop. */
    public void read() {
        rpm1 = motor1.getVelocity() * 60.0 / RobotConfig.INTAKE_TICKS_PER_REV;
        rpm2 = motor2.getVelocity() * 60.0 / RobotConfig.INTAKE_TICKS_PER_REV;
    }

    public double rpm1() { return rpm1; }
    public double rpm2() { return rpm2; }
    public void stop() { set(0.0, 0.0); }
}
