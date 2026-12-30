package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.FlowerArmConfig;

/** The two flower pickup servos. The safe default is fully UP. */
public final class FlowerArm {
    private final Servo servo3B;
    private final Servo servo5B;
    private boolean down;

    public FlowerArm(HardwareMap hardwareMap) {
        servo3B = hardwareMap.get(Servo.class, FlowerArmConfig.SERVO_3B);
        servo5B = hardwareMap.get(Servo.class, FlowerArmConfig.SERVO_5B);
        servo3B.setDirection(Servo.Direction.FORWARD);
        servo5B.setDirection(Servo.Direction.FORWARD);
        down = true;
        setDown(false);
    }

    public void setDown(boolean shouldBeDown) {
        if (shouldBeDown == down) return;
        down = shouldBeDown;
        servo3B.setPosition(down ? FlowerArmConfig.SERVO_3B_DOWN : FlowerArmConfig.SERVO_3B_UP);
        servo5B.setPosition(down ? FlowerArmConfig.SERVO_5B_DOWN : FlowerArmConfig.SERVO_5B_UP);
    }

    public boolean isDown() { return down; }
    public String position() { return down ? "DOWN (flower pickup)" : "UP (stowed)"; }
}
