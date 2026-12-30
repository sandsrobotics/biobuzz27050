package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.PollenSensorConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Knows when the robot is FULL (4 balls; a 5th is a penalty, rule G407): the 1st ball waits at the TOP sensor and the 4th at
 * the BOTTOM one. Lights as in TEST SUITE: YELLOW = ball at the top, GREEN = full.
 * A missing or dead sensor sees no balls, so then the robot is never "full" and the intake works as without sensors.
 */
public final class BallSensors {
    private final DistanceSensor top, bottom;
    private final Servo leftLed, rightLed;
    private boolean topBall, bottomBall, full, ignored, sawBall;
    private double lastReadMs = -1e9, notBothMs, bothMs;   // when both last saw a ball, and when they last did not
    private double color = Double.NaN;

    public BallSensors(HardwareMap hardwareMap) {
        top = hardwareMap.tryGet(DistanceSensor.class, RobotConfig.COLOR_SENSOR_TOP);
        bottom = hardwareMap.tryGet(DistanceSensor.class, RobotConfig.COLOR_SENSOR_BOTTOM);
        leftLed = hardwareMap.tryGet(Servo.class, RobotConfig.LEFT_LED);
        rightLed = hardwareMap.tryGet(Servo.class, RobotConfig.RIGHT_LED);
    }

    /** Every loop, except during a shot. True at the moment the robot becomes full. Reads rarely: each read costs loop time. */
    public boolean update(double nowMs) {
        if (nowMs - lastReadMs < PollenSensorConfig.READ_EVERY_MS) return false;
        lastReadMs = nowMs;
        topBall = sees(top, PollenSensorConfig.TOP_DETECT_CM);
        bottomBall = topBall && sees(bottom, PollenSensorConfig.BOTTOM_DETECT_CM);
        sawBall |= bottomBall;
        if (bottomBall) bothMs = nowMs; else notBothMs = nowMs;

        boolean wasFull = full;
        if (nowMs - notBothMs >= PollenSensorConfig.FULL_AFTER_MS) full = true;       // not just a ball rolling past
        if (nowMs - bothMs >= PollenSensorConfig.EMPTY_AFTER_MS) full = ignored = false;   // it was only balls rushing past
        light(full ? PollenSensorConfig.LED_GREEN : topBall ? PollenSensorConfig.LED_YELLOW : PollenSensorConfig.LED_OFF);
        return full && !wasFull && !ignored;
    }

    /** Balls are being shot. */
    public void shot(double nowMs) {
        full = topBall = bottomBall = false;
        notBothMs = nowMs;
        light(PollenSensorConfig.LED_OFF);
    }

    /** Full, so the intake must stop. */
    public boolean stopIntake() { return full && !ignored; }
    /** The driver says it is not full. Lasts until the sensors stop saying so. */
    public void ignore() { ignored = true; }
    /** Both sensors have seen a ball, so they work. */
    public boolean working() { return sawBall; }

    public String summary() {
        if (top == null || bottom == null) return "NO SENSOR: count the balls yourself";
        return full ? ignored ? "full, but the driver wants more" : "FULL: intake stopped (right bumper = run it anyway)"
                : topBall ? "not full" : "no ball at the top";
    }

    public void lightsOff() { light(PollenSensorConfig.LED_OFF); }

    private static boolean sees(DistanceSensor sensor, double closerThanCm) {
        return sensor != null && sensor.getDistance(DistanceUnit.CM) < closerThanCm;      // not a number = false
    }

    private void light(double newColor) {
        if (newColor == color) return;
        color = newColor;
        if (leftLed != null) leftLed.setPosition(color);
        if (rightLed != null) rightLed.setPosition(color);
    }
}
