package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute.Move;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute;
import org.firstinspires.ftc.teamcode.opmodes.auto.MovePaths;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PanelsRobotView;
import org.firstinspires.ftc.teamcode.robot.MatchState;
import org.firstinspires.ftc.teamcode.robot.Robot;

/**
 * THE MATCH TELEOP (button map: Controls.java). It starts where the autonomous stopped.
 * The driver turns the whole robot to face whichever HIVE cell is up; there is no turret.
 */
@TeleOp(name = "TELEOP", group = "1 Match")
public final class MatchTeleOp extends OpMode {
    private static final double TELEMETRY_PERIOD_S = 0.2;
    private static final double AUTO_DRIVE_TIMEOUT_S = 6.0;
    private static final long AUTO_POSE_MAX_AGE_MS = 10 * 60 * 1000;
    private static final double SECONDS_OF_INTAKE_FOR_4_BALLS = 2.5;   // GUESS: there is no ball sensor

    private Robot robot;
    private Controls controls;
    private boolean blue;
    private boolean farUp;                       // which of our two cells we think is up
    private boolean flowerArmDown;
    private boolean intakeOn;
    private boolean preSpin, autoDriving, poseCarriedOver, wasReady;
    private boolean bursting, burstFeeding;      // one tap = one burst: spin up, aim, open the gates, feed
    private String status = "driving";
    private double intakeSeconds;                // since the last shot, for the "too many balls" warning

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime telemetryTimer = new ElapsedTime();
    private final ElapsedTime autoDriveTimer = new ElapsedTime();
    private final ElapsedTime burstClock = new ElapsedTime();

    // =================================================== INIT ===================================================
    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(200);
        controls = new Controls(gamepad1);
        poseCarriedOver = MatchState.fresh(AUTO_POSE_MAX_AGE_MS);
        if (poseCarriedOver) { blue = MatchState.blue; farUp = MatchState.farCellUp; }
        MatchState.clear(); // consume only a pose saved by the preceding AUTO
        buildRobot();
    }

    private void buildRobot() {
        robot = new Robot(hardwareMap, blue, Constants.create(hardwareMap));
        if (poseCarriedOver && MatchState.blue == blue) {
            robot.follower.setPose(new Pose(MatchState.x, MatchState.y, MatchState.headingRadians));
        } else {
            robot.follower.setPose(MovePaths.pose(blue, FieldConfig.START));
        }
        robot.follower.update();
    }

    @Override
    public void init_loop() {
        robot.update();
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
            telemetry.addData("Aim error", "%.1f deg; turn the robot to face the target", robot.aimErrorDegrees());
            telemetry.addData("Flower arm", robot.flowerArm.position());
            robot.faults.show(telemetry);
        }
    }

    @Override
    public void start() {
        loopTimer.reset();
    }

    // =================================================== LOOP ===================================================
    @Override
    public void loop() {
        robot.update();
        double dt = loopTimer.seconds();
        loopTimer.reset();

        readOneShotButtons();
        robot.aimAt(farUp);
        handleAutomaticDrives();
        drive();
        runShooter(dt);
    }

    private void readOneShotButtons() {
        if (controls.preSpinToggle()) preSpin = !preSpin;
        if (controls.otherHiveUp()) farUp = !farUp;
        if (controls.flowerArmToggle()) flowerArmDown = !flowerArmDown;
        if (controls.intakeToggle()) intakeOn = !intakeOn;
        robot.flowerArm.setDown(flowerArmDown);
        if (controls.resetPosition()) {
            robot.follower.setPose(MovePaths.pose(blue, FieldConfig.START));
            status = "pose reset to configured start (58, 7, 0)";
        }
    }

    /** A = go to the shooting spot, D-pad down = park. Touching the sticks or triggers cancels at once. */
    private void handleAutomaticDrives() {
        boolean wantShootSpot = controls.goToShootingSpot();    // read every loop so the button memory stays right
        boolean wantPark = controls.park();
        if (autoDriving && (controls.driverIsSteering() || !robot.follower.following()
                || autoDriveTimer.seconds() > AUTO_DRIVE_TIMEOUT_S)) {
            robot.follower.stop();
            autoDriving = false;
            status = "driving";
        }
        if (autoDriving) return;
        if (wantShootSpot) startAutoDrive(Move.line("to shooting spot", redFrame(), shootingSpot(), 1.0), "to the shooting spot");
        else if (wantPark) startAutoDrive(MatchRoute.park(redFrame()), "parking");
    }

    private void startAutoDrive(Move move, String label) {
        robot.follower.follow(MovePaths.build(move, blue));
        autoDriving = true;
        status = label;
        autoDriveTimer.reset();
    }

    /** In the red-frame route, face the selected HIVE cell from the shared TeleOp shooting spot. */
    private double[] shootingSpot() {
        double[] spot = FieldConfig.MID_SPOT.clone();
        double[] cell = FieldConfig.cell(false, farUp); // route and spot are in the red coordinate frame
        spot[2] = Math.toDegrees(Math.atan2(cell[1] - spot[1], cell[0] - spot[0]));
        return spot;
    }

    private void drive() {
        if (autoDriving) return;
        robot.follower.manual(controls.forward(), controls.strafe(), controls.turn());
    }

    private void runShooter(double dt) {
        updateBurst();
        boolean shooting = bursting;
        boolean feeding = bursting && burstFeeding;
        double intakePower = intakeOn || feeding ? AutoConfig.INTAKE_POWER : 0.0;
        // Flywheels follow the shot table: while shooting, pre-spin is on, we are driving to the spot, or we are intaking.
        boolean spin = shooting || preSpin || autoDriving || intakeSeconds > 0.3 || intakePower > 0;
        boolean ready = spin && robot.readyToOpenGate();            // flywheels at speed and aimed
        boolean holdGate = controls.holdGateOpen();                 // left bumper: hold the gates open by hand
        robot.shootGate(shooting || holdGate, holdGate);            // a burst opens them once ready; the bumper opens them now
        robot.drive(spin, intakePower, feeding ? ShotConfig.TRANSFER_RPM : 0.0);

        robot.faults.check("shoot", shooting && !feeding, 2.0, () -> "Burst waiting 2 s but not ready: " + robot.notReadyReason());
        if (ready && !wasReady) controls.rumble(120);
        wasReady = ready;
        if (feeding) intakeSeconds = 0.0;
        else if (intakePower > 0) intakeSeconds += dt;
        report(shooting, ready, feeding, intakeSeconds > SECONDS_OF_INTAKE_FOR_4_BALLS);
    }

    /**
     * ONE TAP = ONE BURST. Tap: flywheels spin up; the driver turns the chassis to aim. When both are ready, gates open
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

    // =================================================== helpers ===================================================
    /** Our pose in the RED frame (the route is written once, in red coordinates). */
    private double[] redFrame() {
        Pose p = robot.follower.pose();
        return new double[] {FieldConfig.rotX(blue, p.x()), FieldConfig.rotY(blue, p.y()),
                FieldConfig.rotHeading(blue, Math.toDegrees(p.heading()))};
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
        telemetry.addData("Aiming at", "%s cell (Y flips it)", farUp ? "FAR" : "NEAR");
        telemetry.addData("Aim error", "%.1f deg; front of robot to target", robot.aimErrorDegrees());
        telemetry.addData("Flower arm", robot.flowerArm.position());
        telemetry.addData("Color sorter", "%s / %s => %s", robot.colorSorter.topSeen(),
                robot.colorSorter.bottomSeen(), robot.colorSorter.status());
        telemetry.addData("Doing", status);
        telemetry.addData("Position", "%.1f, %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        if (tooManyBalls) telemetry.addLine("!! maybe holding MORE THAN 4 BALLS (rule G407): shoot or reverse");
        PanelsRobotView.publishMatch(blue ? "Blue" : "Red", p, farUp);
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.shutdown();
        }
    }
}
