package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute;
import org.firstinspires.ftc.teamcode.robot.LoopTimer;
import org.firstinspires.ftc.teamcode.robot.Robot;

/**
 * VK TELEOP: MatchTeleOp plus
 *   A .................. HOLD: drive beside the hive, in line with the cell that is UP
 *   X .................. turret auto aim on / off. If the aim drifts, tap X twice.
 *   LEFT TRIGGER + RIGHT STICK X, auto aim OFF: turn the turret by hand (no parking then)
 *   The intake starts ON, and the Driver Station shows where the loop time goes.
 */
@TeleOp(name = "VKTelOp", group = "1 Match")
public final class VKTelOp extends MatchTeleOp {
    private final LoopTimer timer = new LoopTimer(Robot.TIMER_SECTIONS);
    private Command shootingSpot;

    @Override
    protected void setUp(Robot newRobot) {
        super.setUp(newRobot);
        robot.intakeOn = true;
        robot.timeWith(timer);
        shootingSpot = tasks.driveAndHold(from -> MatchRoute.toShootingSpot(from, robot.hive.farUp(), robot.turret.present()));
    }

    @Override
    protected void extraButtons(double dt) {
        whileHeld(controls.holdShootingSpot(), shootingSpot);
        if (controls.turretAimToggle()) robot.turret.setAutoAim(!robot.turret.autoAim());
        if (turretByHand()) robot.turret.turnByHand(controls.turretStick() * TurretConfig.NUDGE_DEG_PER_SEC * dt);
    }

    private boolean turretByHand() { return !robot.turret.autoAim() && robot.turret.present() && controls.turretByHand(); }

    @Override protected double turn() { return turretByHand() ? 0.0 : controls.turn(); }
    @Override protected boolean mayPark() { return !turretByHand(); }

    @Override protected void extraReport() { timer.show(telemetry); }

    @Override
    public void loop() {
        timer.start();
        super.loop();
        timer.mark(Robot.T_REST);
    }
}
