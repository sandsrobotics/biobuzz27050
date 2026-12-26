package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;

/**
 * Positional-servo turret that covers the FRONT 180 degrees (-90 right .. +90 left of the intake).
 * Servos have no feedback, so "where is it now" is ESTIMATED from the commanded angle and
 * TurretConfig.SLEW_DEGREES_PER_SECOND. All numbers live in config/TurretConfig.
 * Setup order (raised robot): see TurretConfig.
 */
public final class Turret {
    private final Servo servo0, servo1;
    private double commanded;     // degrees, where we told it to go
    private double estimated;     // degrees, where it probably is
    private double trim;          // driver trim, degrees
    private double lastPosition = Double.NaN;

    public Turret(HardwareMap map) {
        servo0 = map.tryGet(Servo.class, TurretConfig.SERVO0);
        servo1 = TurretConfig.USE_SERVO1 ? map.tryGet(Servo.class, TurretConfig.SERVO1) : null;
        setAngle(0);
        estimated = 0;
    }

    public boolean available() { return servo0 != null; }

    /** Degrees from straight ahead, positive = left. Clamped to the soft limit. */
    public void setAngle(double degrees) {
        double limit = TurretConfig.LIMIT_DEGREES;
        commanded = Math.max(-limit, Math.min(limit, degrees + trim));
        double position = TurretConfig.CENTER_POSITION
                + TurretConfig.DIRECTION * commanded / TurretConfig.DEGREES_PER_FULL_TRAVEL;
        position = Math.max(0.0, Math.min(1.0, position));
        // Every servo write is a hub transaction: skip changes too small to matter.
        if (Math.abs(position - lastPosition) < 0.0004) return;
        lastPosition = position;
        if (servo0 != null) servo0.setPosition(position);
        if (servo1 != null) servo1.setPosition(TurretConfig.SERVO1_MIRRORED ? 1.0 - position : position);
    }

    /** Point at a field spot. Returns false if it is behind the robot (outside the window). */
    public boolean aim(double x, double y, double headingRadians, double targetX, double targetY) {
        double wanted = relativeDegrees(x, y, headingRadians, targetX, targetY);
        setAngle(wanted);
        return Math.abs(wanted) <= TurretConfig.LIMIT_DEGREES;
    }

    /** Move the estimate toward the command. Call once per loop with the loop time. */
    public void update(double dtSeconds) {
        double step = TurretConfig.SLEW_DEGREES_PER_SECOND * dtSeconds;
        double diff = commanded - estimated;
        estimated += Math.abs(diff) <= step ? diff : Math.signum(diff) * step;
    }

    /** True when the turret should have arrived (estimate within tolerance of the command). */
    public boolean settled() {
        return Math.abs(commanded - estimated) <= ShotConfig.AIM_TOLERANCE_DEGREES;
    }

    public void addTrim(double degrees) {
        trim = Math.max(-TurretConfig.TRIM_LIMIT_DEGREES, Math.min(TurretConfig.TRIM_LIMIT_DEGREES, trim + degrees));
    }

    public double trim() { return trim; }

    public static double relativeDegrees(double x, double y, double headingRadians,
                                         double targetX, double targetY) {
        double r = Math.atan2(targetY - y, targetX - x) - headingRadians;
        return Math.toDegrees(Math.atan2(Math.sin(r), Math.cos(r)));
    }

    public double angle() { return commanded; }
    public double estimatedAngle() { return estimated; }
}
