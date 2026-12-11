package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.field.FieldManager;
import com.bylazar.field.FieldPresets;
import com.bylazar.field.PanelsField;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.RobotConfig;

import java.util.List;

/** Small live robot marker and planned route for the Panels field widget. */
public final class PanelsRobotView {
    private static final FieldManager FIELD = PanelsField.INSTANCE.getField();
    private static final TelemetryManager TELEMETRY = PanelsTelemetry.INSTANCE.getTelemetry();
    private static boolean initialized;

    private PanelsRobotView() { }

    public static TelemetryManager telemetry() {
        return TELEMETRY;
    }

    public static void publish(String alliance, Pose robotPose) {
        publishRobot(robotPose);
        publishTeleOpRoute(alliance);
        FIELD.update();
        TELEMETRY.addData("Panels field", "Blue = route line; yellow = pickup; green = HIVE; white = robot nose");
    }

    /** Draws the actual autonomous waypoint chain instead of the legacy TeleOp route. */
    public static void publishAuto(String alliance, Pose robotPose, List<Pose> waypoints) {
        if (!initialized) {
            FIELD.setOffsets(FieldPresets.INSTANCE.getPEDRO_PATHING());
            initialized = true;
        }
        boolean blue = "Blue".equalsIgnoreCase(alliance);
        String routeColor = blue ? "#2979ff" : "#ef5350";
        FIELD.setStyle("transparent", routeColor, 0.45);
        if (!waypoints.isEmpty()) {
            FIELD.moveCursor(waypoints.get(0).x(), waypoints.get(0).y());
            for (int i = 1; i < waypoints.size(); i++) {
                FIELD.line(waypoints.get(i).x(), waypoints.get(i).y());
            }
        }
        publishRobot(robotPose);
        FIELD.update();
        TELEMETRY.addData("Panels field", "Alliance color = nominal auto waypoints; white = robot nose");
    }

    private static void publishTeleOpRoute(String alliance) {
        boolean blue = "Blue".equalsIgnoreCase(alliance);
        double startX = blue ? RobotConfig.BLUE_START_X : RobotConfig.RED_START_X;
        double startY = blue ? RobotConfig.BLUE_START_Y : RobotConfig.RED_START_Y;
        double pickupX = blue ? RobotConfig.BLUE_COLLECTION_X : RobotConfig.RED_COLLECTION_X;
        double pickupY = blue ? RobotConfig.BLUE_COLLECTION_Y : RobotConfig.RED_COLLECTION_Y;
        double hiveX = blue ? RobotConfig.BLUE_HIVE_X : RobotConfig.RED_HIVE_X;
        double hiveY = blue ? RobotConfig.BLUE_HIVE_Y : RobotConfig.RED_HIVE_Y;
        String routeColor = blue ? "#2979ff" : "#ef5350";

        FIELD.setStyle("transparent", routeColor, 0.45);
        FIELD.moveCursor(startX, startY);
        FIELD.line(pickupX, pickupY);
        FIELD.moveCursor(pickupX, pickupY);
        FIELD.line(hiveX, hiveY);

        FIELD.setStyle("#ffc857", "#5b4300", 0.3);
        FIELD.moveCursor(pickupX, pickupY);
        FIELD.circle(2.2);
        FIELD.setStyle("#54d6a0", "#14543b", 0.3);
        FIELD.moveCursor(hiveX, hiveY);
        FIELD.circle(2.6);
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
