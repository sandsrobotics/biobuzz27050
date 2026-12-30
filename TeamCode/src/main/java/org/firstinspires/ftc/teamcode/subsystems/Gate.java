package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.config.GateConfig;

/** The two gate servos. Starts CLOSED. {@link #isOpen} turns true once they have had time to swing open. */
public final class Gate {
    private final Servo right, left;
    private boolean wantOpen;
    private double changedAtMs;

    public Gate(HardwareMap map) {
        right = GateConfig.USE_GATES ? map.tryGet(Servo.class, GateConfig.RIGHT_SERVO) : null;
        left = GateConfig.USE_GATES ? map.tryGet(Servo.class, GateConfig.LEFT_SERVO) : null;
        write(false);
    }

    /** Which gate servo is missing from the configuration ("" if none, or if the gates are switched off). */
    public String missing() {
        if (!GateConfig.USE_GATES) return "";
        String text = "";
        if (right == null) text += GateConfig.RIGHT_SERVO + " ";
        if (left == null) text += GateConfig.LEFT_SERVO + " ";
        return text.trim();
    }

    public void setOpen(boolean open, double nowMs) {
        if (open == wantOpen) return;
        wantOpen = open;
        changedAtMs = nowMs;
        write(open);
    }

    /** False when the gates are switched off or both servos are missing: then nothing waits for them. */
    public boolean inUse() { return right != null || left != null; }

    public boolean wantsOpen() { return wantOpen; }

    /** Open and had time to finish moving. */
    public boolean isOpen(double nowMs) { return wantOpen && nowMs - changedAtMs >= GateConfig.OPEN_SECONDS * 1000.0; }

    /** Closed and had time to finish moving (or there are no gates). Only then may the rollers push balls up to them. */
    public boolean isClosed(double nowMs) { return !inUse() || !wantOpen && nowMs - changedAtMs >= GateConfig.OPEN_SECONDS * 1000.0; }

    private void write(boolean open) {
        if (right != null) right.setPosition(open ? GateConfig.RIGHT_OPEN : GateConfig.RIGHT_CLOSED);
        if (left != null) left.setPosition(open ? GateConfig.LEFT_OPEN : GateConfig.LEFT_CLOSED);
    }
}
