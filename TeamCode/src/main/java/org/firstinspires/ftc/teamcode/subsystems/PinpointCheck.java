package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Confirms the Pinpoint is mapped. Pedro's localizer owns all runtime I2C reads and pose updates;
 * this class deliberately does not poll the same device a second time from the OpMode.
 */
public final class PinpointCheck {
    private final GoBildaPinpointDriver pinpoint;

    public PinpointCheck(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
    }

    public boolean ready() { return pinpoint != null; }

    public String fault() {
        return ready() ? null : "Pinpoint '" + RobotConfig.PINPOINT + "' is not mapped in the 2026 BioBuzz Driver Station config";
    }

    public String summary() {
        return ready()
                ? "mapped as '" + RobotConfig.PINPOINT + "' on Control Hub I2C 2; Pedro owns pose reads"
                : "NOT MAPPED: " + fault();
    }
}
