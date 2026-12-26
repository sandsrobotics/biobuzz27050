package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.field.FieldManager;
import com.bylazar.field.FieldPresets;
import com.bylazar.field.PanelsField;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.FieldConfig;

/** Small live robot marker and planned route for the Panels field widget. */
public final class PanelsRobotView {
    private static final FieldManager FIELD = PanelsField.INSTANCE.getField();
    private static final TelemetryManager TELEMETRY = PanelsTelemetry.INSTANCE.getTelemetry();
    private static boolean initialized;

    private PanelsRobotView() { }

    public static TelemetryManager telemetry() {
        return TELEMETRY;
    }

    /**
     * Match view: the robot plus BOTH HIVE cells from config/FieldConfig (the UP one in green).
     * Call a few times a second at most; drawing is slow.
     */
    public static void publishMatch(String alliance, Pose robotPose, boolean farCellUp) {
        boolean blue = "Blue".equalsIgnoreCase(alliance);
        publishRobot(robotPose);
        for (int i = 0; i < 2; i++) {
            boolean far = i == 1;
            double[] cell = FieldConfig.cell(blue, far);
            boolean up = far == farCellUp;
            FIELD.setStyle(up ? "#54d6a0" : "#6b7280", "#14543b", 0.4);
            FIELD.moveCursor(cell[0], cell[1]);
            FIELD.circle(2.6);
        }
        FIELD.update();
    }

    private static void publishRobot(Pose robotPose) {
        if (!initialized) {
            FIELD.setOffsets(FieldPresets.INSTANCE.getPEDRO_PATHING());
            initialized = true;
        }
        double heading = robotPose.heading();
        double noseX = robotPose.x() + 10.0 * Math.cos(heading);
        double noseY = robotPose.y() + 10.0 * Math.sin(heading);
        FIELD.setStyle("#f4f7fb", "#111827", 0.8);
        FIELD.moveCursor(robotPose.x(), robotPose.y());
        FIELD.circle(8.0);
        FIELD.setStyle("transparent", "#111827", 0.8);
        FIELD.moveCursor(robotPose.x(), robotPose.y());
        FIELD.line(noseX, noseY);
    }
}
