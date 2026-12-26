package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * The two separate rollers from TwoBallSpinTest: motor3B is the intake roller and motor2B is the
 * transfer roller. A positive command moves balls toward the launcher.
 * The intake roller uses power while the transfer roller can use either power or a target RPM.
 */
public final class Intake {
    private final DcMotorEx intakeMotor;
    private final DcMotorEx transferMotor;
    private double lastPower = Double.NaN;      // skip hub writes when nothing changed
    private double lastFeedRpm = Double.NaN;
    private double intakeRpm, transferRpm;

    public Intake(HardwareMap hardwareMap) {
        intakeMotor = setUp(hardwareMap.get(DcMotorEx.class, RobotConfig.INTAKE_MOTOR_1), RobotConfig.INTAKE_1_REVERSED);
        transferMotor = setUp(hardwareMap.get(DcMotorEx.class, RobotConfig.INTAKE_MOTOR_2), RobotConfig.INTAKE_2_REVERSED);
    }

    private static DcMotorEx setUp(DcMotorEx motor, boolean reversed) {
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPower(0.0);
        return motor;
    }

    /** collectPower: -1..1 for the intake roller. feedRpm: optional transfer speed; zero follows collectPower. */
    public void set(double collectPower, double feedRpm) {
        boolean collectChanged = collectPower != lastPower;
        if (collectChanged) {
            intakeMotor.setPower(collectPower);
        }
        if (feedRpm != lastFeedRpm) {
            if (feedRpm != 0.0) transferMotor.setVelocity(feedRpm * RobotConfig.INTAKE_TICKS_PER_REV / 60.0);
            else transferMotor.setPower(collectPower);
        } else if (feedRpm == 0.0 && collectChanged) {
            transferMotor.setPower(collectPower);
        }
        lastPower = collectPower;
        lastFeedRpm = feedRpm;
    }

    /** Once per loop. */
    public void read() {
        intakeRpm = intakeMotor.getVelocity() * 60.0 / RobotConfig.INTAKE_TICKS_PER_REV;
        transferRpm = transferMotor.getVelocity() * 60.0 / RobotConfig.INTAKE_TICKS_PER_REV;
    }

    public double rpm1() { return intakeRpm; }
    public double rpm2() { return transferRpm; }
    public void stop() { set(0.0, 0.0); }
}
