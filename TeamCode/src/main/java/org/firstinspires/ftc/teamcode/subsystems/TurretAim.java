package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RobotConfig;

/** Limelight tx feedback for a turret actuator whose Robot Configuration name contains "turret". */
public final class TurretAim {
    private final DcMotor motor;
    private final CRServo continuousServo;
    private final String deviceName;
    private final String mapSummary;

    public TurretAim(HardwareMap hardwareMap) {
        DcMotor foundMotor = null;
        CRServo foundServo = null;
        String foundName = "not found";

        for (DcMotor candidate : hardwareMap.getAll(DcMotor.class)) {
            for (String name : hardwareMap.getNamesOf(candidate)) {
                if (name.toLowerCase().contains("turret")) {
                    foundMotor = candidate;
                    foundName = name;
                    break;
                }
            }
            if (foundMotor != null) break;
        }

        if (foundMotor == null) {
            for (CRServo candidate : hardwareMap.getAll(CRServo.class)) {
                for (String name : hardwareMap.getNamesOf(candidate)) {
                    if (name.toLowerCase().contains("turret")) {
                        foundServo = candidate;
                        foundName = name;
                        break;
                    }
                }
                if (foundServo != null) break;
            }
        }

        motor = foundMotor;
        continuousServo = foundServo;
        deviceName = foundName;
        mapSummary = "motors=" + hardwareMap.getAllNames(DcMotor.class)
                + ", crservos=" + hardwareMap.getAllNames(CRServo.class)
                + ", servos=" + hardwareMap.getAllNames(Servo.class);
        if (motor != null) {
            motor.setPower(0.0);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        if (continuousServo != null) continuousServo.setPower(0.0);
    }

    public boolean isAvailable() {
        return motor != null || continuousServo != null;
    }

    public String deviceName() {
        return deviceName;
    }

    public String mapSummary() {
        return mapSummary;
    }

    /** Positive tx means the target is right of the camera crosshair; verify sign with wheels raised. */
    public void track(double txDegrees) {
        double power = Math.abs(txDegrees) <= RobotConfig.TELEOP_TURRET_TX_DEADBAND_DEGREES
                ? 0.0
                : clip(txDegrees * RobotConfig.TELEOP_TURRET_TX_GAIN
                * RobotConfig.TELEOP_TURRET_DIRECTION,
                -RobotConfig.TELEOP_TURRET_MAX_POWER, RobotConfig.TELEOP_TURRET_MAX_POWER);
        setPower(power);
    }

    public void manual(double input) {
        setPower(clip(input * RobotConfig.TELEOP_TURRET_MAX_POWER,
                -RobotConfig.TELEOP_TURRET_MAX_POWER, RobotConfig.TELEOP_TURRET_MAX_POWER));
    }

    public void stop() {
        setPower(0.0);
    }

    private void setPower(double power) {
        if (motor != null) motor.setPower(power);
        if (continuousServo != null) continuousServo.setPower(power);
    }

    private double clip(double value, double minimum, double maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }
}
