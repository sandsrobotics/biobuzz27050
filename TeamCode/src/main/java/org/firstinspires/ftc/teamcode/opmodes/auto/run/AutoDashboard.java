package org.firstinspires.ftc.teamcode.opmodes.auto.run;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.Route;
import org.firstinspires.ftc.teamcode.pedro.PanelsRobotView;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Driver Station + Panels telemetry for the auto. Telemetry is one of the slowest things in the
 * loop, so it is only built and sent a few times a second (RobotConfig.AUTO_TELEMETRY_PERIOD_SECONDS).
 * It also measures the loop time, so you can see on the Driver Station whether the loop is healthy.
 */
final class AutoDashboard {
    /** Shown first so you can tell the robot is running THIS code and not an older build. */
    static final String BUILD_ID = "BBAUTO-REWRITE-20261210-2";

    private static final double HEALTHY_LOOP_MS = 25.0;

    private final Telemetry telemetry;
    private final Alliance alliance;
    private final Route route;
    private final PinpointHealth pinpoint;
    private final AutoMechanisms mechanisms;
    private final String plan;
    private final List<Pose> panelsWaypoints = new ArrayList<>();
    private final ElapsedTime sendTimer = new ElapsedTime();

    private String localization = "Pinpoint";
    // Reading the launcher encoders costs hub transactions, so the readback is refreshed once a second.
    private final ElapsedTime readbackTimer = new ElapsedTime();
    private String readback = "n/a";

    // Loop-time statistics over the last window.
    private long lastLoopNanos;
    private double windowSumMs;
    private int windowCount;
    private double windowMaxMs;
    private double shownAvgMs;
    private double shownMaxMs;

    AutoDashboard(Telemetry telemetry, Alliance alliance, Route route, PinpointHealth pinpoint,
                  AutoMechanisms mechanisms, String plan, PathBuilder pathBuilder) {
        this.telemetry = telemetry;
        this.alliance = alliance;
        this.route = route;
        this.pinpoint = pinpoint;
        this.mechanisms = mechanisms;
        this.plan = plan;
        for (double[] p : route.waypoints()) {
            panelsWaypoints.add(pathBuilder.pose(p[0], p[1], p[2]));
        }
    }

    void setLocalization(String text) { localization = text; }

    /** Call EVERY loop pass (cheap). It decides for itself when to send. */
    void update(Follower follower, RouteRunner runner) {
        measureLoop();
        if (sendTimer.seconds() < RobotConfig.AUTO_TELEMETRY_PERIOD_SECONDS) return;
        sendTimer.reset();
        shownAvgMs = windowCount == 0 ? 0.0 : windowSumMs / windowCount;
        shownMaxMs = windowMaxMs;
        windowSumMs = 0.0;
        windowCount = 0;
        windowMaxMs = 0.0;

        Pose pose = follower == null ? null : follower.pose();
        String step = runner == null ? "Waiting for START" : runner.stepName();
        String status = runner == null ? "Ready" : runner.status();
        String loop = String.format(Locale.US, "%.1f ms avg, %.1f ms max (%.0f Hz)%s", shownAvgMs,
                shownMaxMs, shownAvgMs > 0.0 ? 1000.0 / shownAvgMs : 0.0,
                shownAvgMs > HEALTHY_LOOP_MS ? "  <-- SLOW" : "");
        String pose3 = pose == null ? "unavailable (Pinpoint not detected)" : poseText(pose);
        String startAt = String.format(Locale.US, "(%.2f, %.2f, %.0f deg)",
                alliance.x(route.startX), alliance.y(route.startY),
                alliance.headingDeg(route.startHeadingDeg));
        String elapsed = runner == null ? "0.0" : String.format(Locale.US, "%.1f / %.1f",
                runner.elapsedSeconds(), RobotConfig.AUTO_TOTAL_TIMEOUT_SECONDS);

        telemetry.addData("BUILD", BUILD_ID);
        telemetry.addData("Alliance / step", alliance.displayName() + " / " + step);
        telemetry.addData("Status", status);
        telemetry.addData("Place robot at", startAt);
        telemetry.addData("Pinpoint", pinpoint.summary());
        telemetry.addData("Localization", localization);
        telemetry.addData("Pose x / y / heading", pose3);
        telemetry.addData("Follower", follower == null ? "unavailable" : follower.mode());
        telemetry.addData("Loop time", loop);
        telemetry.addData("Auto seconds", elapsed);
        telemetry.addData("Plan", plan);
        telemetry.addData("Skipped", runner == null ? "nothing" : runner.skipped());
        telemetry.addData("Launcher target / intake", String.format(Locale.US, "%.0f RPM / %.0f%%",
                mechanisms.targetRpm(), mechanisms.intakePower() * 100.0));
        telemetry.addData("Feed", mechanisms.feedState());
        telemetry.addData("Launcher actual / intake", readback());

        PanelsRobotView.telemetry().addData("BUILD", BUILD_ID);
        PanelsRobotView.telemetry().addData("Auto", alliance.displayName() + " / " + step);
        PanelsRobotView.telemetry().addData("Status", status);
        PanelsRobotView.telemetry().addData("Pinpoint", pinpoint.summary());
        PanelsRobotView.telemetry().addData("Pose", pose3);
        PanelsRobotView.telemetry().addData("Loop time", loop);
        PanelsRobotView.telemetry().addData("Auto seconds", elapsed);
        PanelsRobotView.telemetry().addData("Plan", plan);
        if (pose != null) PanelsRobotView.publishAuto(alliance.displayName(), pose, panelsWaypoints);
        // Panels pushes its own telemetry and then the Driver Station's.
        PanelsRobotView.telemetry().update(telemetry);
    }

    private String readback() {
        if (readbackTimer.seconds() >= 1.0 || "n/a".equals(readback)) {
            readback = mechanisms.actualSummary();
            readbackTimer.reset();
        }
        return readback;
    }

    private void measureLoop() {
        long now = System.nanoTime();
        if (lastLoopNanos != 0L) {
            double ms = (now - lastLoopNanos) / 1.0e6;
            windowSumMs += ms;
            windowCount++;
            windowMaxMs = Math.max(windowMaxMs, ms);
        }
        lastLoopNanos = now;
    }

    private static String poseText(Pose pose) {
        return String.format(Locale.US, "(%.1f, %.1f, %.1f deg)", pose.x(), pose.y(),
                Math.toDegrees(pose.heading()));
    }
}
