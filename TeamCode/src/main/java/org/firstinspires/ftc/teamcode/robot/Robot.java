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
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.config.GateConfig;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveCamera;

import java.util.List;

/**
 * THE ROBOT: one class shared by autonomous and TeleOp. It owns the hardware, runs the once-per-loop
 * housekeeping (bulk-read cache, follower, speeds, turret aim) and answers the shooting questions
 * ("what RPM?", "are we at speed?", "are we aimed?") in ONE place.
 *
 * Call {@link #update()} exactly once at the top of every loop.
 * Aim: odometry always points the turret at the chosen cell; the camera only corrects it.
 */
public final class Robot {
    public final boolean blue;
    public final Follower follower;
    public final Launcher launcher;
    public final Intake intake;
    public final Gate gate;
    public final Turret turret;
    public final HiveCamera camera;
    public final PinpointCheck pinpoint;
    /** Problems in plain English; shows nothing while all is well. */
    public final Faults faults = new Faults();

    private final List<LynxModule> hubs;
    private final ElapsedTime clock = new ElapsedTime();
    private double lastMs;
    private boolean aimFar;                 // which of OUR cells the turret follows
    private boolean turretFollowing = true;
    private double shotRpmNow;
    private boolean spinning, gateWanted;
    private double collectCommand, feedCommand;

    public Robot(HardwareMap hardwareMap, boolean blue, Follower follower) {
        this.blue = blue;
        this.follower = follower;
        hubs = hardwareMap.getAll(LynxModule.class);
        // Bulk caching: each hub is read once per loop instead of once per call.
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        launcher = new Launcher(hardwareMap);
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        turret = new Turret(hardwareMap);
        camera = new HiveCamera(hardwareMap, blue);
        pinpoint = new PinpointCheck(hardwareMap);
        clock.reset();
    }

    /** Once per loop, FIRST. */
    public void update() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double now = clock.milliseconds();
        double dt = Math.max(0.0, Math.min(0.1, (now - lastMs) / 1000.0));
        lastMs = now;
        follower.update();
        if (turretFollowing) {
            Pose p = follower.pose();
            double[] cell = FieldConfig.cell(blue, aimFar);
            double odo = Turret.relativeDegrees(p.x(), p.y(), p.heading(), cell[0], cell[1]);
            camera.corrector.record(now, turret.estimatedAngle(), odo);
            camera.update(now, FieldConfig.isRear(blue, aimFar));
            turret.setAngle(odo + camera.corrector.bias());
        }
        turret.update(dt);
        shotRpmNow = shotRpm();
        launcher.update(shotRpmNow, now);
        intake.read();
        checkHealth(now);
    }

    public double nowMs() { return lastMs; }

    // ---- aiming ----------------------------------------------------------------------------
    /** Choose which of OUR cells the turret (and the shot speed) follow. false = near, true = far. */
    public void aimAt(boolean farCell) { aimFar = farCell; }
    public boolean aimingFar() { return aimFar; }
    /** Stop the turret following (e.g. while the driver trims by hand). */
    public void followTarget(boolean on) { turretFollowing = on; }

    // ---- shooting questions ------------------------------------------------------------------
    /** Floor distance to the cell we are aiming at, from odometry. */
    public double shotDistance() {
        Pose p = follower.pose();
        return ShotTable.distanceToCell(blue, aimFar, p.x(), p.y());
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

    /** Turret has arrived AND (if the camera saw our cell recently) the tag is centred. */
    public boolean aimed() {
        if (!turret.settled()) return false;
        double err = camera.lastErrorDegrees();
        boolean recent = camera.secondsSinceSeen(lastMs) < 0.5 && !Double.isNaN(err);
        return !recent || Math.abs(err) <= 1.5 + ShotConfig.AIM_TOLERANCE_DEGREES;
    }

    /** Flywheels at speed and turret aimed: time to open the gates. */
    public boolean readyToOpenGate() { return flywheelsAtSpeed() && aimed(); }

    /** Ready AND the gates have finished opening: the feeder may push balls. */
    public boolean readyToFeed() { return readyToOpenGate() && (!gate.inUse() || gate.isOpen(lastMs)); }

    /**
     * THE GATE RULE, used by auto and TeleOp. Call every loop.
     * Closed by default. While {@code shooting}, the gates open once the flywheels are at speed and the turret is aimed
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
            double err = camera.lastErrorDegrees();
            return turret.settled() ? String.format(java.util.Locale.US, "camera says the tag is %.1f deg off", err) : "turret still turning";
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
        faults.check("turret", !turret.available(), 0.0,
                () -> "Turret servo '" + TurretConfig.SERVO0 + "' is not in the robot configuration (TurretConfig.SERVO0 vs the Driver Station config)");
        faults.check("limelight", !camera.present(), 0.0,
                () -> "Limelight '" + org.firstinspires.ftc.teamcode.config.VisionConfig.LIMELIGHT_NAME + "' is not in the robot configuration: aiming by odometry only");
        faults.check("limelight-data", camera.present() && camera.secondsSinceAnyData(now) > 2.0, 0.0,
                () -> String.format(java.util.Locale.US, "Limelight sends no data for %.1f s (USB / power / network): aiming by odometry only", camera.secondsSinceAnyData(now)));
        faults.check("launcher", spinning && shotRpmNow > 0 && !launcher.atSpeed(now), ShotConfig.MAX_SPINUP_WAIT_SECONDS + 1.0,
                this::launcherProblem);
        boolean intakeOn = Math.abs(collectCommand) > 0.3 || feedCommand > 0;
        faults.check("intake", intakeOn && (Math.abs(intake.rpm1()) < 30 || Math.abs(intake.rpm2()) < 30), 1.0,
                () -> String.format(java.util.Locale.US, "Intake commanded but %s reads %.0f rpm, %s reads %.0f rpm: a jam, an unplugged encoder, or the wrong port",
                        RobotConfig.INTAKE_MOTOR_1, intake.rpm1(), RobotConfig.INTAKE_MOTOR_2, intake.rpm2()));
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

    public void stopMechanisms() { launcher.stop(); intake.stop(); gate.setOpen(false, lastMs); }

    public void shutdown() {
        stopMechanisms();
        follower.stop();
        camera.stop();
    }
}
