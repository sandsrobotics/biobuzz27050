package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

import java.util.Locale;

/**
 * Watches the goBILDA Pinpoint BEFORE the match. refresh() is an I2C read: call it a few times a
 * second in init and once at START, never every loop of the run. ready() must be true to start.
 */
public final class PinpointCheck {
    private final GoBildaPinpointDriver pinpoint;
    private String fault = "not checked yet";
    private String summary = "not checked yet";

    public PinpointCheck(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
        if (pinpoint == null) {
            fault = "'" + RobotConfig.PINPOINT + "' is not in the robot configuration";
            summary = fault;
        }
    }

    public void refresh() {
        if (pinpoint == null) return;
        try {
            pinpoint.update();
            int version = pinpoint.getDeviceVersion();
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            summary = String.format(Locale.US, "id=%d version=%d status=%s",
                    pinpoint.getDeviceID(), version, status);
            fault = version > 0 && status == GoBildaPinpointDriver.DeviceStatus.READY ? null : summary;
        } catch (RuntimeException exception) {
            fault = "read failed: " + exception.getMessage();
            summary = fault;
        }
    }

    public boolean ready() { return fault == null; }
    public String fault() { return fault; }
    public String summary() { return ready() ? "READY (" + summary + ")" : "NOT READY (" + summary + ")"; }
}
