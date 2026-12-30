package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.subsystems.PinpointCheck;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.config.GateConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.BallSensors;
import org.firstinspires.ftc.teamcode.subsystems.CellTurret;
import org.firstinspires.ftc.teamcode.subsystems.FlowerArm;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.ColorSorter;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveCamera;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveState;

import java.util.List;
import java.util.function.IntConsumer;

/**
 * THE ROBOT, shared by the auto and the TeleOps: all hardware, and everything that runs ALL THE TIME (turret and flywheels
 * follow the cell, the camera watches the HIVE). Things it does once in a while are in Tasks.
 *
 * Every loop: robot.update(), then Scheduler.execute() (the tasks), then robot.act().
 */
public final class Robot {
    public final boolean blue;
    public final Follower follower;
    public final Launcher launcher;
    public final Intake intake;
    public final Gate gate;
    /** Off: color1 / color2 are not responding, and reading them costs loop time. */
    private static final boolean USE_COLOR_SORTER = false;
    private final ColorSorter colorSorter;
    /** Stops the intake at 4 balls. Only in the TeleOps; null in the auto. */
    public BallSensors balls;
    public final FlowerArm flowerArm;
    public final CellTurret turret;
    /** Which of our two cells is up. */
    public final HiveState hive;
    public final PinpointCheck pinpoint;
    /** Problems in plain English; shows nothing while all is well. */
    public final Faults faults = new Faults();

    private final List<LynxModule> hubs;
    private final ElapsedTime clock = new ElapsedTime();
    private double lastMs;
    private boolean aimFar;
    private double shotRpmNow;
    private boolean running;                     // START was pressed
    private double collectCommand, feedCommand;

    // ---- switches for the tasks and the driver; act() turns them into motor commands ----
    /** Intake runs (never while a shot is waiting: it would push balls through the open gates). */
    public boolean intakeOn;
    /** Set by Tasks.shoot(): a shot is going on (first it waits), the gates open for it, the balls are being pushed out right now. */
    public boolean shooting, shotGates, feeding;
    /** Hold the gates open by hand. The intake stops: it would push the balls into the flywheels. */
    public boolean gatesByHand;
    /** Point the turret straight ahead instead of at the cell. */
    public boolean turretStraight;
    /** Let the camera correct which cell is up (never during a shot). */
    public boolean watchHive;
    private IntConsumer rumble = ms -> { };

    public Robot(HardwareMap hardwareMap, boolean blue, CellTurret turret, boolean farUp) {
        this(hardwareMap, blue, turret, farUp, Constants.createWithCaps(hardwareMap, AutoConfig.MAX_VELOCITY, AutoConfig.MAX_DECELERATION));
    }

    Robot(HardwareMap hardwareMap, boolean blue, CellTurret turret, boolean farUp, Follower follower) {
        this.blue = blue;
        this.follower = follower;
        this.turret = turret;
        hive = new HiveState(blue, farUp);
        hubs = hardwareMap.getAll(LynxModule.class);
        // Bulk caching: each hub is read once per loop instead of once per call.
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        launcher = new Launcher(hardwareMap);
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        colorSorter = USE_COLOR_SORTER ? new ColorSorter(hardwareMap) : null;
        flowerArm = new FlowerArm(hardwareMap);
        pinpoint = new PinpointCheck(hardwareMap);
        clock.reset();
    }

    /** Once per loop, FIRST. */
    public void update() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double now = clock.milliseconds();
        lastMs = now;
        follower.update();
        mark(T_ODOMETRY);
        shotRpmNow = shotRpm();
        launcher.update(shotRpmNow, now);   // first motor read: the hub's bulk read happens here
        intake.read();
        mark(T_MOTOR_READS);
        if (colorSorter != null) colorSorter.update();
        if (balls != null) {
            if (shooting) { if (feeding) balls.shot(now); }
            else if (balls.update(now) && intakeOn) rumble(400);
        }
        mark(T_COLOR);
        checkHealth(now);
        mark(T_HEALTH);
    }

    // ---- loop timing (optional: a TeleOp passes a LoopTimer whose first sections are these) ----------
    public static final int T_ODOMETRY = 0, T_MOTOR_READS = 1, T_COLOR = 2, T_HEALTH = 3, T_REST = 4;
    public static final String[] TIMER_SECTIONS = {"odometry+wheels", "motor reads", "color sensors", "health", "tasks, turret, report"};
    private LoopTimer timer;

    public void timeWith(LoopTimer timer) { this.timer = timer; }

    private void mark(int section) { if (timer != null) timer.mark(section); }

    public double nowMs() { return lastMs; }

    // ---- aiming ----------------------------------------------------------------------------
    /** Choose which of OUR cells the chassis faces and the shot speed follows. */
    public void aimAt(boolean farCell) { aimFar = farCell; }
    public boolean aimingFar() { return aimFar; }

    // ---- shooting questions ------------------------------------------------------------------
    /** Floor distance to the selected HIVE cell, from odometry. */
    public double shotDistance() {
        Pose p = follower.pose();
        return ShotTable.distanceToCell(blue, aimFar, p.x(), p.y());
    }

    /** Too close to the HIVE for a shot to go in (ShotConfig.MIN_SHOT_DISTANCE_IN). */
    public boolean tooCloseToShoot() {
        return shotDistance() < ShotConfig.MIN_SHOT_DISTANCE_IN;
    }

    /** Target flywheel RPM from the shot table, snapped to ShotConfig.RPM_STEP. */
    public double shotRpm() {
        double rpm = ShotTable.rpm(shotDistance());
        double step = ShotConfig.RPM_STEP;
        return step > 0 ? Math.round(rpm / step) * step : rpm;
    }

    public double targetRpm() { return shotRpmNow; }

    public boolean flywheelsAtSpeed() {
        return launcher.atSpeed(lastMs);
    }

    /** Signed angle from robot-front to the selected cell; positive means turn left. */
    public double aimErrorDegrees() {
        Pose p = follower.pose();
        double startX = FieldConfig.rotX(blue, FieldConfig.START[0]);
        double startY = FieldConfig.rotY(blue, FieldConfig.START[1]);
        if (!aimFar && Math.hypot(p.x() - startX, p.y() - startY) <= 4.0) {
            // The configured start is physically placed facing the near HIVE; keep this exact user pose.
            double startHeading = Math.toRadians(FieldConfig.rotHeading(blue, FieldConfig.START[2]));
            double difference = startHeading - p.heading();
            return Math.toDegrees(Math.atan2(Math.sin(difference), Math.cos(difference)));
        }
        double[] cell = FieldConfig.cell(blue, aimFar);
        double wanted = Math.atan2(cell[1] - p.y(), cell[0] - p.x());
        double difference = wanted - p.heading();
        return Math.toDegrees(Math.atan2(Math.sin(difference), Math.cos(difference)));
    }

    /** Only the flywheel speed counts. The turret always aims by itself, but it never holds a shot back. */
    public boolean readyToShoot() { return flywheelsAtSpeed(); }

    // ---- health: cheap checks, each only speaks up when something is really wrong ------------------
    private void checkHealth(double now) {
        Pose p = follower.pose();
        faults.check("odo", !Double.isFinite(p.x()) || !Double.isFinite(p.y()) || !Double.isFinite(p.heading()), 0.0,
                () -> "Odometry pose is not a number: Pinpoint '" + RobotConfig.PINPOINT + "' lost (cable, power, or its calibration)");
        faults.check("pinpoint", !pinpoint.ready(), 1.5, () -> "Pinpoint '" + RobotConfig.PINPOINT + "' not ready: " + pinpoint.fault());
        faults.check("gate", !gate.missing().isEmpty(), 0.0,
                () -> "Gate servo not in the robot configuration: " + gate.missing() + " (GateConfig). Balls can fly out; shooting still works if the gate is open by hand");
        faults.check("launcher", running && shotRpmNow > 0 && !launcher.atSpeed(now), ShotConfig.MAX_SPINUP_WAIT_SECONDS + 1.0,
                this::launcherProblem);
        boolean collecting = Math.abs(collectCommand) > 0.3;
        boolean transferring = Math.abs(feedCommand) > 0.0;
        boolean intakeFault = collecting
                ? Math.abs(intake.rpm1()) < 30 || Math.abs(intake.rpm2()) < 30
                : transferring && Math.abs(intake.rpm2()) < 30;
        faults.check("intake", intakeFault, 1.0, () -> collecting
                ? String.format(java.util.Locale.US, "Intake/transfer commanded but %s reads %.0f rpm, %s reads %.0f rpm: jam, cable, or wrong port",
                        RobotConfig.INTAKE_MOTOR_1, intake.rpm1(), RobotConfig.INTAKE_MOTOR_2, intake.rpm2())
                : String.format(java.util.Locale.US, "Transfer commanded but %s reads %.0f rpm: jam, cable, or wrong port",
                        RobotConfig.INTAKE_MOTOR_2, intake.rpm2()));
    }

    private String launcherProblem() {
        double t = shotRpmNow, a = launcher.rpm1(), b = launcher.rpm2();
        String why;
        if (a < -50 || b < -50) why = "negative rpm: flip LAUNCHER_1_REVERSED / LAUNCHER_2_REVERSED in config/RobotConfig";
        else if (a < 0.2 * t && b < 0.2 * t) why = "neither flywheel turns: battery, motor cables, or the names in config/RobotConfig";
        else if (a < 0.2 * t) why = RobotConfig.LAUNCHER_MOTOR_1 + " does not turn: its cable, port or encoder";
        else if (b < 0.2 * t) why = RobotConfig.LAUNCHER_MOTOR_2 + " does not turn: its cable, port or encoder";
        else why = "slow to speed: low battery, or retune LAUNCHER_P/F in config/ShotConfig";
        return String.format(java.util.Locale.US, "Launcher not at speed: target %.0f rpm, %s %.0f, %s %.0f. %s",
                t, RobotConfig.LAUNCHER_MOTOR_1, a, RobotConfig.LAUNCHER_MOTOR_2, b, why);
    }

    // ---- mechanisms ---------------------------------------------------------------------------
    /** Call when START is pressed. Nothing moves before. */
    public void start() {
        running = true;
        turret.start();
    }

    /** Once per loop, LAST: aim, watch the HIVE and send the motor commands. Flywheels always run at shot speed. */
    public void act() {
        turret.update(lastMs, follower.pose(), aimFar, turretStraight);
        HiveCamera.Up seen = hive.look(turret.webcam());
        if (watchHive && !shooting && hive.update(lastMs, seen)) rumble(200);

        launcher.setRpm(shotRpmNow);
        boolean collect = intakeOn && !shooting && !full();
        gate.setOpen(shotGates || gatesByHand || GateConfig.OPEN_WHILE_INTAKING && collect, lastMs);
        // After a shot the intake waits until the gates are shut, or the next ball would go straight through them.
        collect &= GateConfig.OPEN_WHILE_INTAKING || gate.isClosed(lastMs);
        collectCommand = feeding || collect ? AutoConfig.INTAKE_POWER : 0.0;
        feedCommand = feeding ? ShotConfig.TRANSFER_RPM : 0.0;
        intake.set(collectCommand, feedCommand);
    }

    /** 4 balls on board: the intake stays off until they are shot. */
    public boolean full() { return balls != null && balls.stopIntake(); }

    /** Where rumble() goes: the driver's controller. */
    public void rumbleOn(IntConsumer rumble) { this.rumble = rumble; }
    public void rumble(int ms) { rumble.accept(ms); }

    public void stopMechanisms() {
        launcher.stop();
        intake.stop();
        gate.setOpen(false, lastMs);
        flowerArm.setDown(false);
        if (balls != null) balls.lightsOff();
    }

    public void shutdown() {
        stopMechanisms();
        follower.stop();
    }
}
