package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute;
import org.firstinspires.ftc.teamcode.opmodes.auto.MovePaths;
import org.firstinspires.ftc.teamcode.pedro.PanelsRobotView;
import org.firstinspires.ftc.teamcode.robot.MatchState;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.Tasks;
import org.firstinspires.ftc.teamcode.subsystems.BallSensors;
import org.firstinspires.ftc.teamcode.subsystems.CellTurret;

/**
 * THE MATCH TELEOP (button map: Controls). Buttons start the same tasks as the auto (robot/Tasks). It starts where the auto
 * stopped. The turret aims at the cell that is UP by itself; without turret servos the driver turns the whole robot to aim.
 * VKTelOp is this one plus a few buttons.
 *
 * START WITH THE TURRET POINTING STRAIGHT AHEAD. It only moves after PLAY.
 */
@TeleOp(name = "TELEOP", group = "1 Match")
public class MatchTeleOp extends OpMode {
    private static final double TELEMETRY_PERIOD_S = 0.25;
    private static final long AUTO_POSE_MAX_AGE_MS = 10 * 60 * 1000;
    private static final double SECONDS_OF_INTAKE_FOR_4_BALLS = 2.5;   // GUESS: only used until the ball sensors have seen a ball
    private static final double BACK_HOLD_S = 1.0;

    protected Robot robot;
    protected Tasks tasks;
    protected Controls controls;
    private Command shoot, toFront, park;
    private Command held;                        // the drive whose button is held now, null = the sticks drive
    private CellTurret turret;                   // kept when the alliance changes: reopening its camera can crash

    private boolean blue, poseCarriedOver, wasReady;
    /** Start side: false = AUDIENCE wall, true = SCORING (rear) wall. Static: remembered between runs. */
    private static boolean scoringSide;
    private double intakeSeconds;                // since the last shot
    private final ElapsedTime loopTimer = new ElapsedTime(), telemetryTimer = new ElapsedTime(), backTimer = new ElapsedTime();

    // =================================================== INIT ===================================================
    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(250);
        controls = new Controls(gamepad1);
        poseCarriedOver = MatchState.fresh(AUTO_POSE_MAX_AGE_MS);
        if (poseCarriedOver) blue = MatchState.blue;
        MatchState.clear();                      // only a pose saved by the auto right before this
        buildRobot();
    }

    private void buildRobot() {
        if (turret == null) turret = new CellTurret(hardwareMap, blue);
        else turret.setAlliance(blue);
        setUp(new Robot(hardwareMap, blue, turret, poseCarriedOver && MatchState.farCellUp));
        if (poseCarriedOver) robot.follower.setPose(new Pose(MatchState.x, MatchState.y, MatchState.headingRadians));
        robot.follower.update();
    }

    /** The tasks behind the buttons. */
    protected void setUp(Robot newRobot) {
        robot = newRobot;
        robot.watchHive = true;
        robot.balls = new BallSensors(hardwareMap);
        robot.rumbleOn(controls::rumble);
        robot.follower.setPose(startPose());
        tasks = new Tasks(robot);
        shoot = tasks.shoot(ShotConfig.SHOT_WAIT_SECONDS, true);
        toFront = tasks.driveAndHold(from -> MatchRoute.toFront(from, robot.hive.farUp()));
        park = tasks.driveAndHold(MatchRoute::toPark);
    }

    private double[] startRed() { return FieldConfig.start(blue, scoringSide); }
    private Pose startPose() { return MovePaths.pose(blue, startRed()); }

    @Override
    public void init_loop() {
        robot.update();
        turret.lookOnly();
        Pose now = robot.follower.pose();
        robot.hive.learnTilt(turret.webcam(), new double[] {now.x(), now.y()});

        boolean wantBlue = controls.chooseBlue() || blue && !controls.chooseRed();
        boolean sidePressed = controls.chooseScoringStart() || controls.chooseAudienceStart();
        boolean wantScoring = sidePressed ? controls.chooseScoringStart() : scoringSide;
        if (wantBlue != blue || wantScoring != scoringSide || sidePressed && poseCarriedOver) {
            blue = wantBlue;
            scoringSide = wantScoring;
            poseCarriedOver = false;             // the driver chose: use that start spot, not the auto's pose
            robot.shutdown();
            buildRobot();
        }

        if (telemetryTimer.seconds() < TELEMETRY_PERIOD_S) return;
        telemetryTimer.reset();
        telemetry.addData("Alliance", "%s   (D-pad left = RED, right = BLUE)", blue ? "BLUE" : "RED");
        telemetry.addData("Start", "%s   (D-pad down = AUDIENCE side, up = SCORING side)",
                poseCarriedOver ? "carried over from the auto" : scoringSide ? "SCORING side" : "AUDIENCE side");
        telemetry.addData("Pose", "x=%.1f y=%.1f heading=%.0f", now.x(), now.y(), Math.toDegrees(now.heading()));
        telemetry.addData("Pinpoint", robot.pinpoint.summary());
        telemetry.addData("Turret", turret.present() ? "found - point it STRAIGHT AHEAD (it moves at PLAY)" : "NOT FOUND: turn the robot to aim");
        telemetry.addData("Hive webcam", turret.cameraStatus());
        telemetry.addData("Cells", robot.hive.heights(turret.webcam()));
        telemetry.addData("Flower arm", robot.flowerArm.position());
        robot.faults.show(telemetry);
    }

    @Override
    public void start() {
        Scheduler.reset();                       // Ivy remembers tasks from the last OpMode
        robot.start();
        loopTimer.reset();
    }

    // =================================================== LOOP ===================================================
    @Override
    public void loop() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        robot.update();
        buttons(dt);
        if (held == null) robot.follower.manual(controls.forward(), controls.strafe(), turn());
        robot.aimAt(robot.hive.farUp());
        Scheduler.execute();
        robot.act();
        rumbleWhenReady();
        intakeSeconds = robot.feeding ? 0 : robot.intakeOn ? intakeSeconds + dt : intakeSeconds;
        report();
    }

    protected void buttons(double dt) {
        if (controls.shootBurst()) {
            if (robot.shooting) Scheduler.cancel(shoot);
            else if (robot.tooCloseToShoot()) robot.rumble(500);
            else Scheduler.schedule(shoot);
        }
        if (controls.intakeToggle()) {
            if (robot.intakeOn && robot.full()) robot.balls.ignore();     // stopped because full, but the driver knows better
            else robot.intakeOn = !robot.intakeOn;
        }
        if (controls.flowerArmToggle()) robot.flowerArm.setDown(!robot.flowerArm.isDown());
        if (controls.otherHiveUp()) robot.hive.driverFlip(robot.nowMs());
        resetPoseWhenBackHeld();
        whileHeld(controls.holdFrontSpot(), toFront);
        whileHeld(controls.holdPark() && mayPark(), park);
        extraButtons(dt);
    }

    /** What only this TeleOp has. VKTelOp replaces these four. */
    protected void extraButtons(double dt) { robot.gatesByHand = controls.holdGateOpen(); }
    protected double turn() { return controls.turn(); }
    protected boolean mayPark() { return true; }
    protected void extraReport() { }

    /** Runs a drive while its button is held. The first button wins until it is let go. */
    protected final void whileHeld(boolean button, Command drive) {
        if (button && held == null) {
            held = drive;
            Scheduler.schedule(drive);
        } else if (!button && held == drive) {
            held = null;
            Scheduler.cancel(drive);
        }
    }

    private void resetPoseWhenBackHeld() {
        if (!controls.backHeld() || held != null) backTimer.reset();
        if (backTimer.seconds() < BACK_HOLD_S) return;
        backTimer.reset();
        robot.follower.setPose(startPose());
        robot.rumble(300);
    }

    private void rumbleWhenReady() {
        boolean ready = robot.readyToShoot() && !robot.tooCloseToShoot();
        if (ready && !wasReady) robot.rumble(120);
        wasReady = ready;
    }

    /** Only what the driver needs, a few times a second (each line costs loop time). */
    private void report() {
        if (telemetryTimer.seconds() < TELEMETRY_PERIOD_S) return;
        telemetryTimer.reset();
        robot.faults.show(telemetry);
        telemetry.addData("Balls", robot.balls.summary());
        if (!robot.balls.working() && intakeSeconds > SECONDS_OF_INTAKE_FOR_4_BALLS) telemetry.addLine("!! maybe holding MORE THAN 4 BALLS (rule G407): shoot or reverse");
        telemetry.addData("READY TO SHOOT", wasReady ? "YES" : robot.tooCloseToShoot() ? "NO - TOO CLOSE, back up" : "waiting for the flywheels");
        telemetry.addData("Doing", robot.shooting || held != null ? tasks.doing() : "driving");
        telemetry.addData("Shot", "%.0f in, %.0f RPM (now %.0f / %.0f)",
                robot.shotDistance(), robot.targetRpm(), robot.launcher.rpm1(), robot.launcher.rpm2());
        telemetry.addData("Hive", robot.hive.summary());
        telemetry.addData("Turret", turret.present() ? turret.summary() : String.format("none: turn the robot %.1f deg", robot.aimErrorDegrees()));
        Pose p = robot.follower.pose();
        telemetry.addData("Position", "%.1f, %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        extraReport();
        PanelsRobotView.publishMatch(blue ? "Blue" : "Red", p, robot.hive.farUp());
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (robot != null) robot.shutdown();
        if (turret != null) turret.close();
    }
}
