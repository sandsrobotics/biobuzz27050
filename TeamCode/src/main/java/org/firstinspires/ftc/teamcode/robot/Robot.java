package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.subsystems.PinpointCheck;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.config.GateConfig;
import org.firstinspires.ftc.teamcode.config.VisionConfig;
import org.firstinspires.ftc.teamcode.subsystems.FlowerArm;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.ColorSorter;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveCamera;

import java.util.List;

/**
 * THE ROBOT: one class shared by autonomous and TeleOp. It owns the hardware, runs the once-per-loop
 * housekeeping (bulk-read cache, follower, speeds) and answers the shooting questions
 * ("what RPM?", "are we at speed?", "are we aimed?") in ONE place.
 *
 * Call {@link #update()} exactly once at the top of every loop.
 * There is no turret: the driver or auto turns the whole robot until its front faces the chosen cell.
 */
public final class Robot {
    public final boolean blue;
    public final Follower follower;
    public final Launcher launcher;
    public final Intake intake;
    public final Gate gate;
    public final ColorSorter colorSorter;
    public final FlowerArm flowerArm;
    public final HiveCamera camera;
    public final PinpointCheck pinpoint;
    /** Problems in plain English; shows nothing while all is well. */
    public final Faults faults = new Faults();

    private final List<LynxModule> hubs;
    private final ElapsedTime clock = new ElapsedTime();
    private double lastMs;
    private boolean aimFar;
    private double shotRpmNow;
    private boolean spinning, gateWanted;
    private double collectCommand, feedCommand;
    private Boolean turretAimed;   // null = no turret aiming: the chassis must face the cell (see useTurretAim)

    public Robot(HardwareMap hardwareMap, boolean blue, Follower follower) {
        this(hardwareMap, blue, follower, true);
    }

    /** The autonomous can disable color hardware so it is not required or polled during a match route. */
    public Robot(HardwareMap hardwareMap, boolean blue, Follower follower, boolean useColorSorter) {
        this.blue = blue;
        this.follower = follower;
        hubs = hardwareMap.getAll(LynxModule.class);
        // Bulk caching: each hub is read once per loop instead of once per call.
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        launcher = new Launcher(hardwareMap);
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        colorSorter = useColorSorter ? new ColorSorter(hardwareMap) : null;
        flowerArm = new FlowerArm(hardwareMap);
        camera = new HiveCamera(hardwareMap, blue);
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
        camera.update(now, FieldConfig.isRear(blue, aimFar));
        mark(T_LIMELIGHT);
        shotRpmNow = shotRpm();
        launcher.update(shotRpmNow, now);   // first motor read: the hub's bulk read happens here
        intake.read();
        mark(T_MOTOR_READS);
        if (colorSorter != null) colorSorter.update();
        mark(T_COLOR);
        checkHealth(now);
        mark(T_HEALTH);
    }

    // ---- loop timing (optional: a TeleOp passes a LoopTimer whose first sections are these) ----------
    public static final int T_ODOMETRY = 0, T_LIMELIGHT = 1, T_MOTOR_READS = 2, T_COLOR = 3, T_HEALTH = 4;
    public static final String[] TIMER_SECTIONS = {"odometry+wheels", "limelight", "motor reads", "color sensors", "health"};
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

    /**
     * For a TeleOp with turret auto aim (VKTelOp): pass whether the TURRET is on the cell every loop, and
     * that replaces the chassis-facing check below. null = back to chassis aiming. Auto never calls this.
     */
    public void useTurretAim(Boolean turretOnTarget) { turretAimed = turretOnTarget; }

    /** The whole robot faces the selected cell; a recent Limelight frame may tighten the check. */
    public boolean aimed() {
        if (turretAimed != null) return turretAimed;
        if (Math.abs(aimErrorDegrees()) > ShotConfig.CHASSIS_AIM_TOLERANCE_DEGREES) return false;
        double err = camera.lastErrorDegrees();
        boolean recent = camera.secondsSinceSeen(lastMs) < 0.5 && !Double.isNaN(err);
        return !recent || Math.abs(err - VisionConfig.AIM_TARGET_TX_DEGREES) <= ShotConfig.AIM_TOLERANCE_DEGREES;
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

    /** Flywheels at speed and chassis aimed: time to open the gates. */
    public boolean readyToOpenGate() { return flywheelsAtSpeed() && aimed(); }

    /** Ready AND the gates have finished opening: the feeder may push balls. */
    public boolean readyToFeed() { return readyToOpenGate() && (!gate.inUse() || gate.isOpen(lastMs)); }

    /**
     * THE GATE RULE, used by auto and TeleOp. Call every loop.
     * Closed by default. While {@code shooting}, the gates open once the flywheels are at speed and the chassis is aimed
     * (or at once if {@code force}), and then STAY open until shooting ends, even if the RPM dips after a ball.
     */
    public void shootGate(boolean shooting, boolean force) {
        gateWanted = shooting && (gate.wantsOpen() || force || readyToOpenGate());
    }

    /** Why we are not ready to feed, in words (for the Driver Station). */
    public String notReadyReason() {
        if (!flywheelsAtSpeed()) {
            return String.format(java.util.Locale.US, "flywheels %.0f / %.0f rpm (target %.0f)", launcher.rpm1(), launcher.rpm2(), shotRpmNow);
        }
        if (!aimed()) {
            if (turretAimed != null) return "turret not on the cell yet (see \"Turret angle / target\")";
            double err = camera.lastErrorDegrees();
            if (Math.abs(aimErrorDegrees()) > ShotConfig.CHASSIS_AIM_TOLERANCE_DEGREES) {
                return String.format(java.util.Locale.US, "turn robot toward target (%.1f deg left/right)", aimErrorDegrees());
            }
            return String.format(java.util.Locale.US, "camera says the tag is %.1f deg off target", err - VisionConfig.AIM_TARGET_TX_DEGREES);
        }
        return "gates not open yet (" + GateConfig.RIGHT_SERVO + "/" + GateConfig.LEFT_SERVO + "): wrong positions in GateConfig or servos unpowered";
    }

    // ---- health: cheap checks, each only speaks up when something is really wrong ------------------
    private void checkHealth(double now) {
        Pose p = follower.pose();
        faults.check("odo", !Double.isFinite(p.x()) || !Double.isFinite(p.y()) || !Double.isFinite(p.heading()), 0.0,
                () -> "Odometry pose is not a number: Pinpoint '" + RobotConfig.PINPOINT + "' lost (cable, power, or its calibration)");
        faults.check("pinpoint", !pinpoint.ready(), 1.5, () -> "Pinpoint '" + RobotConfig.PINPOINT + "' not ready: " + pinpoint.fault());
        faults.check("gate", !gate.missing().isEmpty(), 0.0,
                () -> "Gate servo not in the robot configuration: " + gate.missing() + " (GateConfig). Balls can fly out; shooting still works if the gate is open by hand");
        faults.check("launcher", spinning && shotRpmNow > 0 && !launcher.atSpeed(now), ShotConfig.MAX_SPINUP_WAIT_SECONDS + 1.0,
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
    /** Flywheels follow the shot table when spin is true. */
    public void drive(boolean spin, double intakePower, double transferRpm) {
        spinning = spin; collectCommand = intakePower; feedCommand = transferRpm;
        launcher.setRpm(spin ? shotRpmNow : 0.0);
        intake.set(intakePower, transferRpm);
        gate.setOpen(gateWanted || (GateConfig.OPEN_WHILE_INTAKING && intakePower > 0.3), lastMs);
    }

    public void stopMechanisms() {
        launcher.stop();
        intake.stop();
        gate.setOpen(false, lastMs);
        flowerArm.setDown(false);
    }

    public void shutdown() {
        stopMechanisms();
        follower.stop();
        camera.stop();
    }
}
