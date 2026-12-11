package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.opmodes.auto.route.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.auto.run.AutoController;

/**
 * The BioBuzz autonomous OpMode. Red and Blue are one-line subclasses that only say which alliance
 * they are; everything else lives in the {@code auto} package:
 *
 * <pre>
 *   route/BioBuzzRoute.java   what the robot does (edit this to change the route)
 *   run/AutoController.java       wires everything together and runs the loop
 *   run/RouteRunner.java          plays the route, decides when steps end, parks on time
 *   run/PathBuilder.java          hands the route's legs to Pedro
 *   run/AutoMechanisms.java       launcher and intake commands
 *   run/AutoDashboard.java        telemetry and loop-time readout
 * </pre>
 *
 * This class is only the FTC lifecycle. See TeamCode/AUTONOMOUS.md for the overview.
 */
public abstract class BioBuzzAutoBase extends OpMode {
    protected abstract Alliance alliance();

    private AutoController auto;

    @Override
    public void init() {
        auto = new AutoController(hardwareMap, telemetry, alliance());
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
