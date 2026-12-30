package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;

/**
 * The two flywheel motors, set up exactly like the original Two Ball Spin test:
 * BRAKE, RUN_USING_ENCODER, the PIDF from ShotConfig, speed commanded as setVelocity(rpm * 28 / 60).
 */
public final class Launcher {
    private final DcMotorEx motor1;
    private final DcMotorEx motor2;
    private double lastCommand = Double.NaN;   // skip hub writes when nothing changed
    private double rpm1, rpm2;
    /** Steady = changed less than this in this time. (The encoder reads in steps of about 43 RPM.) */
    private static final double STEADY_RPM = 50, STEADY_MS = 300;
    private boolean steady;
    private double before1, before2, checkedMs;
    private double atSpeedSinceMs = Double.NaN;

    public Launcher(HardwareMap hardwareMap) {
        motor1 = setUp(hardwareMap.get(DcMotorEx.class, RobotConfig.LAUNCHER_MOTOR_1), RobotConfig.LAUNCHER_1_REVERSED);
        motor2 = setUp(hardwareMap.get(DcMotorEx.class, RobotConfig.LAUNCHER_MOTOR_2), RobotConfig.LAUNCHER_2_REVERSED);
    }

    private static DcMotorEx setUp(DcMotorEx motor, boolean reversed) {
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
                ShotConfig.LAUNCHER_P, ShotConfig.LAUNCHER_I, ShotConfig.LAUNCHER_D, ShotConfig.LAUNCHER_F));
        motor.setPower(0.0);
        return motor;
    }

    /** Spin both flywheels at this speed (0 = stop). */
    public void setRpm(double rpm) {
        if (rpm == lastCommand) return;
        lastCommand = rpm;
        if (rpm == 0.0) {
            motor1.setPower(0.0);
            motor2.setPower(0.0);
        } else {
            motor1.setVelocity(rpm * RobotConfig.LAUNCHER_TICKS_PER_REV / 60.0);
            motor2.setVelocity(rpm * RobotConfig.LAUNCHER_TICKS_PER_REV / 60.0);
        }
    }

    /** Once per loop: read the real speeds and update the "at speed" timer for this target. */
    public void update(double targetRpm, double nowMs) {
        rpm1 = motor1.getVelocity() * 60.0 / RobotConfig.LAUNCHER_TICKS_PER_REV;
        rpm2 = motor2.getVelocity() * 60.0 / RobotConfig.LAUNCHER_TICKS_PER_REV;
        if (nowMs - checkedMs >= STEADY_MS) {
            steady = Math.abs(rpm1 - before1) <= STEADY_RPM && Math.abs(rpm2 - before2) <= STEADY_RPM;
            before1 = rpm1;
            before2 = rpm2;
            checkedMs = nowMs;
        }
        double off = Math.max(Math.abs(rpm1 - targetRpm), Math.abs(rpm2 - targetRpm));
        boolean there = targetRpm > 0 && (off <= ShotConfig.READY_TOLERANCE_RPM || steady && off <= ShotConfig.STEADY_TOLERANCE_RPM);
        if (!there) atSpeedSinceMs = Double.NaN;
        else if (Double.isNaN(atSpeedSinceMs)) atSpeedSinceMs = nowMs;
    }

    /** At speed (both motors) and stayed there long enough that it is not a passing wobble. */
    public boolean atSpeed(double nowMs) {
        return !Double.isNaN(atSpeedSinceMs) && (nowMs - atSpeedSinceMs) / 1000.0 >= ShotConfig.READY_HOLD_SECONDS;
    }

    public double rpm1() { return rpm1; }
    public double rpm2() { return rpm2; }
    public void stop() { setRpm(0.0); }
}
