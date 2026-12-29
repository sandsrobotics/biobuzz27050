package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.opmodes.auto.MovePaths;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PanelsRobotView;
import org.firstinspires.ftc.teamcode.robot.MatchState;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.subsystems.CellTurret;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveState;

/**
 * THE MATCH TELEOP (button map: Controls.java). It starts where the autonomous stopped.
 * The turret aims at whichever HIVE cell is UP (the turret webcam checks it; Y corrects it), so the robot only has to face it
 * roughly. A burst waits until the flywheels AND the aim are ready. Hold left bumper (in front of the up hive) or left
 * trigger (park) to drive there (HeldDrives). Without turret servos in the configuration the driver turns the whole robot to aim.
 */
@TeleOp(name = "TELEOP", group = "1 Match")
public final class MatchTeleOp extends OpMode {
    private static final double TELEMETRY_PERIOD_S = 0.2;
    private static final long AUTO_POSE_MAX_AGE_MS = 10 * 60 * 1000;
    private static final double SECONDS_OF_INTAKE_FOR_4_BALLS = 2.5;   // GUESS: there is no ball sensor

    private Robot robot;
    private Controls controls;
    private boolean blue;
    private HiveState hive;                      // which of our two cells is up
    private CellTurret turret;                   // aims by itself, with the webcam: same as the auto
    private HeldDrives held;                     // hold left bumper / left trigger to drive somewhere
    private boolean flowerArmDown;
    private boolean intakeOn;
    private boolean preSpin, poseCarriedOver, wasReady;
    private boolean bursting, burstFeeding;      // one tap = one burst: spin up, aim, open the gates, feed
    private String status = "driving";
    private double intakeSeconds;                // since the last shot, for the "too many balls" warning

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();
    private final ElapsedTime burstClock = new ElapsedTime();

    // =================================================== INIT ===================================================
    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(200);
        controls = new Controls(gamepad1);
        poseCarriedOver = MatchState.fresh(AUTO_POSE_MAX_AGE_MS);
        if (poseCarriedOver) { blue = MatchState.blue; }
        MatchState.clear(); // consume only a pose saved by the preceding AUTO
        buildRobot();
    }

    private void buildRobot() {
        // Same speed caps as the auto (see AutoConfig). Stick driving is not affected.
        // false = color sorter off: color1/color2 are not responding. Remove it to sort again.
        robot = new Robot(hardwareMap, blue, Constants.createWithCaps(hardwareMap,
                AutoConfig.MAX_VELOCITY, AutoConfig.MAX_DECELERATION), false);
        if (poseCarriedOver && MatchState.blue == blue) {
            robot.follower.setPose(new Pose(MatchState.x, MatchState.y, MatchState.headingRadians));
        } else {
            robot.follower.setPose(MovePaths.pose(blue, FieldConfig.START));
        }
        robot.follower.update();
        if (turret != null) turret.close();
        turret = new CellTurret(hardwareMap, blue);
        hive = new HiveState(blue, poseCarriedOver && MatchState.farCellUp);
        held = new HeldDrives(robot.follower, blue, controls);
    }

    @Override
    public void init_loop() {
        robot.update();
        turret.lookOnly();
        hive.learnTilt(turret.webcam(), new double[] {robot.follower.pose().x(), robot.follower.pose().y()});
        boolean wantBlue = controls.chooseBlue() || (blue && !controls.chooseRed());
        if (wantBlue != blue) {                  // alliance changed: rebuild cleanly for the other side
            blue = wantBlue;
            poseCarriedOver = false;
            robot.shutdown();
            buildRobot();
        }
        if (telemetryTimer.seconds() > TELEMETRY_PERIOD_S) {
            telemetryTimer.reset();
            telemetry.addData("Alliance", blue ? "BLUE" : "RED");
            telemetry.addLine("D-pad left = RED, D-pad right = BLUE");
            telemetry.addData("Start position", poseCarriedOver ? "carried over from the auto" : "default start corner");
            telemetry.addData("Pinpoint", robot.pinpoint.summary());
            telemetry.addData("Turret", turret.present() ? "found - point it STRAIGHT AHEAD (it moves at PLAY)" : "NOT FOUND: turn the robot to aim");
            telemetry.addData("Hive webcam", turret.cameraStatus());
            telemetry.addData("Cells", hive.heights(turret.webcam()));
            telemetry.addData("Flower arm", robot.flowerArm.position());
            robot.faults.show(telemetry);
        }
    }

    @Override
    public void start() {
        loopTimer.reset();
        turret.start();
    }

    // =================================================== LOOP ===================================================
    @Override
    public void loop() {
        robot.update();
        double dt = loopTimer.seconds();
        loopTimer.reset();

        readOneShotButtons();
        robot.aimAt(hive.farUp());
        aimTurret();
        held.update(false, controls.holdFrontSpot(), controls.holdPark(), hive.farUp(), bursting, turret.present());
        drive();
        runShooter(dt);
    }

    private void readOneShotButtons() {
        if (controls.preSpinToggle()) preSpin = !preSpin;
        if (controls.otherHiveUp()) hive.driverFlip(robot.nowMs());
        if (controls.flowerArmToggle()) flowerArmDown = !flowerArmDown;
        if (controls.intakeToggle()) intakeOn = !intakeOn;
        robot.flowerArm.setDown(flowerArmDown);
        if (controls.resetPosition()) {
            robot.follower.setPose(MovePaths.pose(blue, FieldConfig.START));
            status = "pose reset to the start by our GARDEN";
        }
    }

    /** The turret follows the up cell every loop; the webcam says when the other one went up. */
    private void aimTurret() {
        turret.update(robot.nowMs(), robot.follower.pose(), hive.farUp(), false);
        robot.useTurretAim(turret.present() ? (Boolean) turret.onTarget(false) : null);
        // Not during a burst: those balls belong to the old cell.
        if (!bursting && hive.update(robot.nowMs(), hive.look(turret.webcam(), robot.camera))) controls.rumble(200);
    }

    private void drive() {
        if (held.active()) return;
        robot.follower.manual(controls.forward(), controls.strafe(), controls.turn());
    }

    private void runShooter(double dt) {
        updateBurst();
        boolean shooting = bursting;
        boolean feeding = bursting && burstFeeding;
        double intakePower = intakeOn || feeding ? AutoConfig.INTAKE_POWER : 0.0;
        // Flywheels follow the shot table: while shooting, pre-spin is on, we are driving to the spot, or we are intaking.
        boolean spin = shooting || preSpin || held.active() || intakeSeconds > 0.3 || intakePower > 0;
        boolean ready = spin && robot.readyToOpenGate();            // flywheels at speed and aimed
        boolean holdGate = controls.holdGateOpen();                 // X: hold the gates open by hand
        robot.shootGate(shooting || holdGate, holdGate);            // a burst opens them once ready; X opens them now
        robot.drive(spin, intakePower, feeding ? ShotConfig.TRANSFER_RPM : 0.0);

        robot.faults.check("shoot", shooting && !feeding, 2.0, () -> "Burst waiting 2 s but not ready: " + robot.notReadyReason());
        if (ready && !wasReady) controls.rumble(120);
        wasReady = ready;
        if (feeding) intakeSeconds = 0.0;
        else if (intakePower > 0) intakeSeconds += dt;
        report(shooting, ready, feeding, intakeSeconds > SECONDS_OF_INTAKE_FOR_4_BALLS);
    }

    /**
     * ONE TAP = ONE BURST. Tap: flywheels spin up and the turret aims. When both are ready, gates open
     * and the intake feeds for ShotConfig.BURST_SECONDS so every ball goes out. Tap again to cancel.
     */
    private void updateBurst() {
        boolean tapped = controls.shootBurst();
        if (tapped && bursting) { bursting = false; burstFeeding = false; status = "burst cancelled"; return; }
        if (tapped) { bursting = true; burstFeeding = false; burstClock.reset(); status = "burst: spinning up and aiming"; }
        if (!bursting) return;
        if (!burstFeeding) {
            if (robot.readyToFeed()) { burstFeeding = true; burstClock.reset(); status = "burst: FIRING"; }
            else if (burstClock.seconds() > ShotConfig.BURST_READY_TIMEOUT_SECONDS) {
                robot.faults.note("Burst cancelled, not ready after " + ShotConfig.BURST_READY_TIMEOUT_SECONDS + " s: " + robot.notReadyReason());
                bursting = false; status = "driving";
            }
        } else if (burstClock.seconds() >= ShotConfig.BURST_SECONDS) {
            bursting = false; burstFeeding = false; status = "driving";    // gates close, intake stops
        }
    }

    private void report(boolean shooting, boolean ready, boolean feeding, boolean tooManyBalls) {
        if (telemetryTimer.seconds() < TELEMETRY_PERIOD_S) return;
        telemetryTimer.reset();
        Pose p = robot.follower.pose();
        robot.faults.show(telemetry);
        telemetry.addData("READY TO SHOOT", ready ? "YES" : "no");
        telemetry.addData("Shot", feeding ? String.format("FIRING (%.1f s left, gates open)", Math.max(0.0, ShotConfig.BURST_SECONDS - burstClock.seconds())) : shooting ? (!robot.flywheelsAtSpeed() ? "waiting for flywheels" : !robot.aimed() ? "waiting for aim" : "opening gates") : "-");
        telemetry.addData("Distance / target RPM", "%.1f in / %.0f RPM (actual %.0f, %.0f)",
                robot.shotDistance(), robot.targetRpm(), robot.launcher.rpm1(), robot.launcher.rpm2());
        telemetry.addData("Hive", hive.summary() + ", Y flips it");
        telemetry.addData("Aim", turret.present() ? turret.summary() : String.format("%.1f deg; turn the robot", robot.aimErrorDegrees()));
        telemetry.addData("Flower arm", robot.flowerArm.position());
        telemetry.addData("Doing", held.active() && !bursting ? held.status() : status);
        telemetry.addData("Position", "%.1f, %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        if (tooManyBalls) telemetry.addLine("!! maybe holding MORE THAN 4 BALLS (rule G407): shoot or reverse");
        PanelsRobotView.publishMatch(blue ? "Blue" : "Red", p, hive.farUp());
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.shutdown();
        }
        if (turret != null) turret.close();
    }
}
