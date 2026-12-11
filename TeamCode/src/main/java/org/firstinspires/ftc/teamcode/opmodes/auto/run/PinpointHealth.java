package org.firstinspires.ftc.teamcode.opmodes.auto.run;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConfig;

import java.util.Locale;

/**
 * Watches the goBILDA Pinpoint BEFORE the match. {@link #refresh} reads the device (an I2C
 * transaction), so call it a few times a second in init and once at START, never inside the run loop.
 */
final class PinpointHealth {
    private static final int EXPECTED_DEVICE_ID = 2;

    private final GoBildaPinpointDriver pinpoint;
    private String fault = "not checked yet";
    private String summary = "not checked yet";

    PinpointHealth(HardwareMap hardwareMap) {
        // tryGet: a missing Pinpoint is reported as a fault instead of crashing INIT.
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
        if (pinpoint == null) {
            fault = "'" + RobotConfig.PINPOINT + "' is not in the robot configuration";
            summary = fault;
        }
    }

    boolean available() { return pinpoint != null; }

    void refresh() {
        if (pinpoint == null) return;
        try {
            pinpoint.update();
            int id = pinpoint.getDeviceID();
            int version = pinpoint.getDeviceVersion();
            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            summary = String.format(Locale.US, "id=%d version=%d status=%s", id, version, status);
            boolean healthy = id == EXPECTED_DEVICE_ID && version != 0
                    && status == GoBildaPinpointDriver.DeviceStatus.READY;
            fault = healthy ? null : summary;
        } catch (RuntimeException exception) {
            fault = "read failed: " + exception.getMessage();
            summary = fault;
        }
    }

    boolean ready() { return fault == null; }

    /** Null when healthy, otherwise a description of what is wrong. */
    String fault() { return fault; }

    String summary() { return ready() ? "READY (" + summary + ")" : "NOT READY (" + summary + ")"; }
}
