package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.opmodes.auto.route.RouteModel.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.auto.run.AutoController;

/**
 * FTC lifecycle adapter for Red and Blue autonomous. Normal edits belong in two places:
 * {@code route/BioBuzzRoute.java} for the route and {@code RobotConfig.java} for tuning values.
 * {@code run/AutoController.java} runs the auto and contains its supporting implementation.
 */
public abstract class BioBuzzAutoBase extends OpMode {
    protected abstract Alliance alliance();
    protected boolean useMechanisms() { return true; }
    protected boolean useTestRobotConstants() { return false; }
    protected boolean driveOnlyFullRoutePreview() { return false; }
    protected boolean fullRouteNoTimeLimit() { return false; }

    private AutoController auto;

    @Override
    public void init() {
        auto = new AutoController(hardwareMap, telemetry, alliance(), useMechanisms(),
                useTestRobotConstants(), driveOnlyFullRoutePreview(), fullRouteNoTimeLimit());
    }

    @Override
    public void init_loop() {
        auto.initLoop();
    }

    @Override
    public void start() {
        auto.start();
    }

    @Override
    public void loop() {
        auto.loop();
    }

    @Override
    public void stop() {
        if (auto != null) auto.stop();
    }
}
