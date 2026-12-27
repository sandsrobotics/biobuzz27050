package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.TurretConfig;

/**
 * The launcher turret (settings: config/TurretConfig). Angles are degrees clockwise from straight ahead.
 * The servos have no feedback, so {@link #angle()} is an estimate: it moves toward the target at
 * TurretConfig.SPEED_DEG_PER_SEC. The turret must point straight ahead when the OpMode starts.
 */
public final class Turret {
    private final Servo right, left;   // either may be null (not in the configuration)
    private boolean rightLimp, leftLimp;  // remembered, so we don't ask the hub every loop
    private final ElapsedTime clock = new ElapsedTime();
    private double angle, target;

    public Turret(HardwareMap map) {
        right = map.tryGet(Servo.class, TurretConfig.RIGHT_SERVO);
        left = map.tryGet(Servo.class, TurretConfig.LEFT_SERVO);
    }

    public boolean present() { return right != null || left != null; }

    /** Where the turret should point (clipped to the limits). */
    public void setTarget(double deg) { target = Range.clip(deg, TurretConfig.MIN_DEG, TurretConfig.MAX_DEG); }
    public double target() { return target; }
    /** Estimated angle now (0 if there is no turret). */
    public double angle() { return present() ? angle : 0.0; }
    public boolean atTarget() { return Math.abs(target - angle()) < TurretConfig.TURRET_TOLERANCE_DEG; }

    /** Once per loop: moves the estimate toward the target and commands the servos. */
    public void update() {
        double maxStep = TurretConfig.SPEED_DEG_PER_SEC * clock.seconds();
        clock.reset();
        angle += Range.clip(target - angle, -maxStep, maxStep);
        double offset = (TurretConfig.REVERSED ? -angle : angle) * TurretConfig.GEAR_RATIO / TurretConfig.SERVO_RANGE_DEG;
        rightLimp = drive(right, TurretConfig.RIGHT_CENTER + offset, rightLimp);
        leftLimp = drive(left, TurretConfig.LEFT_OPPOSITE ? TurretConfig.LEFT_CENTER - offset
                : TurretConfig.LEFT_CENTER + offset, leftLimp);
    }

    /** Restarts the speed clock (call when PLAY is pressed, so the first step isn't huge). */
    public void resetClock() { clock.reset(); }

    public String positions() {
        return String.format("%s / %s", right == null ? "-" : String.format("%.3f", right.getPosition()),
                left == null ? "-" : String.format("%.3f", left.getPosition()));
    }

    /**
     * A servo asked past the end of its travel goes limp instead of holding at the end and fighting the
     * other. Returns the new limp state; the hub is only told when it changes.
     */
    private static boolean drive(Servo servo, double position, boolean wasLimp) {
        if (servo == null) return wasLimp;
        boolean limp = position < 0.0 || position > 1.0;
        if (limp != wasLimp && servo instanceof ServoImplEx) {
            if (limp) ((ServoImplEx) servo).setPwmDisable();
            else ((ServoImplEx) servo).setPwmEnable();
        }
        if (!limp) servo.setPosition(position);   // also powers the servo up again
        return limp;
    }
}
