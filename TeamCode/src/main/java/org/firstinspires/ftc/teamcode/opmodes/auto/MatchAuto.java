package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.pedro.PanelsRobotView;
import org.firstinspires.ftc.teamcode.robot.MatchState;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.Tasks;
import org.firstinspires.ftc.teamcode.subsystems.CellTurret;

/**
 * THE MATCH AUTO. The plans are nearStart() and farStart() below: lists of tasks (robot/Tasks), played one after the other.
 *  - NEAR start: AutoRedAud, AutoBlueFar.   - FAR start: AutoRedFar, AutoBlueAud.
 * PLACE THE ROBOT WITH THE TURRET POINTING STRAIGHT AHEAD.
 */
public abstract class MatchAuto extends OpMode {
    private static final boolean NEAR = false, FAR = true;       // our two cells
    /** The turret must point straight ahead when the auto ends: TeleOp assumes it starts that way. */
    private static final double TURRET_STRAIGHT_AT_SECONDS = 29.3;

    private final boolean blue, farStart;
    private final ElapsedTime clock = new ElapsedTime(), telemetryClock = new ElapsedTime();
    private Robot robot;
    private Tasks tasks;
    private boolean finished;
    private int shots;

    protected MatchAuto(boolean blue, boolean farStart) {
        this.blue = blue;
        this.farStart = farStart;
    }

    // =================================================== THE PLANS ===================================================
    /** By our GARDEN: preload, garden, flower. */
    private Command nearStart() {
        return sequential(
                shoot(AutoConfig.FIRST_SHOT_WAIT_SECONDS),                  // the preload: we are placed facing the near cell
                tasks.aimAt(FAR),
                tasks.drive(MatchRoute.TO_GARDEN),
                tasks.collect(
                        tasks.drive(MatchRoute.INTO_GARDEN),
                        tasks.waitSeconds(AutoConfig.GARDEN_DWELL_SECONDS, "collecting in the garden")),
                tasks.drive(MatchRoute.GARDEN_TO_FAR_CELL),
                shoot(ShotConfig.SHOT_WAIT_SECONDS),
                flowerThenShootAndPark(FieldConfig.FAR_SPOT));
    }

    /** At the far wall: our partner should tip the HIVE, then the far cell in front of us is up. Decided once. */
    private Command farStart() {
        return sequential(
                tasks.aimAt(FAR),
                tasks.waitForTip(AutoConfig.WAIT_FOR_PARTNER_TIP_SECONDS),
                conditional(() -> robot.hive.farUp(),
                        sequential(
                                shoot(AutoConfig.FIRST_SHOT_WAIT_SECONDS),
                                flowerThenShootAndPark(FieldConfig.START_FAR)),
                        sequential(
                                tasks.aimAt(NEAR),
                                tasks.drive(MatchRoute.FAR_START_TO_NEAR_CELL),
                                shoot(AutoConfig.FIRST_SHOT_WAIT_SECONDS),
                                tasks.park(FieldConfig.NEAR_SPOT))));
    }

    private Command flowerThenShootAndPark(double[] from) {
        return sequential(
                tasks.flower(from),
                tasks.drive(MatchRoute.FLOWER_TO_FAR_CELL),
                shoot(ShotConfig.SHOT_WAIT_SECONDS),
                tasks.park(FieldConfig.FAR_RETURN));
    }

    /** Shoot, and count the balls: that tells the TeleOp which cell should be up. */
    private Command shoot(double maxWaitSeconds) {
        return sequential(tasks.shoot(maxWaitSeconds, false), instant(() -> { shots++; robot.hive.shotLoad(4, robot.nowMs()); }));
    }

    // =================================================== OPMODE ===================================================
    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(200);
        CellTurret turret = new CellTurret(hardwareMap, blue);
        turret.useCamera = false;                // aim from the field map; the camera only watches for the tip
        setUp(new Robot(hardwareMap, blue, turret, false));      // the near cell is up before every match (manual 10.3.1)
    }

    private void setUp(Robot newRobot) {
        robot = newRobot;
        tasks = new Tasks(robot);
        robot.follower.setPose(startPose());
        robot.follower.update();
    }

    private Pose startPose() { return MovePaths.pose(blue, farStart ? FieldConfig.START_FAR : FieldConfig.START); }

    @Override
    public void init_loop() {
        robot.update();
        robot.turret.lookOnly();
        Pose start = startPose();
        robot.hive.learnBeforeMatch(robot.turret.webcam(), new double[] {start.x(), start.y()});
        if (telemetryClock.seconds() < 0.25) return;
        telemetryClock.reset();
        telemetry.addData("Place robot", "%s, back to the %s wall, facing the HIVE (x=%.1f y=%.1f heading=%.0f)", blue ? "BLUE" : "RED",
                blue == farStart ? "AUDIENCE" : "FAR (scoring table)", start.x(), start.y(), Math.toDegrees(start.heading()));
        telemetry.addData("Auto will start", robot.pinpoint.ready() ? "YES" : "NO - fix the Pinpoint first");
        telemetry.addData("Pinpoint", robot.pinpoint.summary());
        telemetry.addData("Turret", robot.turret.present() ? "found - point it STRAIGHT AHEAD" : "NOT FOUND");
        telemetry.addData("Hive webcam", robot.turret.cameraStatus());
        telemetry.addData("Cells", robot.hive.heights(robot.turret.webcam()));
        robot.faults.show(telemetry);
    }

    @Override
    public void start() {
        Scheduler.reset();                       // Ivy remembers tasks from the last OpMode
        robot.start();
        robot.turretStraight = true;
        clock.reset();
        if (!robot.pinpoint.ready()) return;     // stays where it is; the Driver Station says why
        robot.follower.setPose(startPose());
        robot.follower.update();                 // sync the localizer pose before the first path
        Scheduler.schedule(sequential(farStart ? farStart() : nearStart(), instant(this::finish)));
    }

    @Override
    public void loop() {
        robot.update();
        // Ivy needs one execute() per finished step. Several per loop = no waiting between steps (saves about 0.7 s in total).
        for (int i = 0; i < 4; i++) Scheduler.execute();
        if (clock.seconds() >= TURRET_STRAIGHT_AT_SECONDS) robot.turretStraight = true;
        robot.act();
        report();
    }

    private void finish() {
        finished = true;
        savePose();
        robot.follower.stop();
    }

    /** For the TeleOp: where we are and which cell is up. */
    private void savePose() {
        Pose p = robot.follower.pose();
        MatchState.save(blue, p.x(), p.y(), p.heading(), robot.hive.farUp());
    }

    private void report() {
        if (telemetryClock.seconds() < 0.2) return;
        telemetryClock.reset();
        Pose p = robot.follower.pose();
        robot.faults.show(telemetry);
        telemetry.addData("Doing", finished ? "done" : tasks.doing());
        telemetry.addData("Time", "%.1f s   shots %d", clock.seconds(), shots);
        telemetry.addData("Hive", robot.hive.summary());
        telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Shot range / target RPM", "%.1f in / %.0f RPM (actual %.0f / %.0f)",
                robot.shotDistance(), robot.targetRpm(), robot.launcher.rpm1(), robot.launcher.rpm2());
        telemetry.addData("Turret", robot.turret.summary());
        PanelsRobotView.publishMatch(blue ? "Blue" : "Red", p, robot.aimingFar());
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (robot == null) return;
        if (!finished) savePose();
        robot.shutdown();
        robot.turret.close();
    }
}
