package org.firstinspires.ftc.teamcode.robot;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.FlowerArmConfig;
import org.firstinspires.ftc.teamcode.config.GateConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute.Move;
import org.firstinspires.ftc.teamcode.opmodes.auto.MovePaths;
import org.firstinspires.ftc.teamcode.opmodes.auto.PathDrive;

import java.util.List;
import java.util.function.Function;

/**
 * EVERYTHING THE ROBOT CAN DO, one method per task, for the auto AND the TeleOps. Each method returns an Ivy Command:
 *   in an auto ..... put them in a list: sequential(shoot(3), aimAt(true), drive(MatchRoute.TO_GARDEN), ...)
 *   on a button .... Scheduler.schedule(task) starts it, Scheduler.cancel(task) stops it
 * Things that run all the time (aiming, flywheel speed, motor outputs) are not tasks: they are in Robot.
 *
 * NEW TASK: copy a short one below. If a list is cancelled, Ivy also calls setEnd() of steps that never started, so
 * setEnd() must be harmless: only switch things off there.
 */
public final class Tasks {
    /** A drive that ends further than this from its spot was blocked. */
    private static final double BLOCKED_IN = 4.0;

    private final Robot robot;
    private final PathDrive path;
    private String doing = "ready";

    public Tasks(Robot robot) {
        this.robot = robot;
        path = new PathDrive(robot.follower, robot.blue);
    }

    /** For the Driver Station. */
    public String doing() {
        return robot.shooting ? "shooting at the " + (robot.aimingFar() ? "far" : "near") + " cell" : doing;
    }

    // =================================================== shooting ===================================================
    /**
     * Wait until the flywheels are ready (at most maxWaitSeconds), then feed all balls without stopping.
     * keepShut (TeleOp): the gates stay SHUT until then. The auto opens them while it waits: that saves half a second.
     */
    public Command shoot(double maxWaitSeconds, boolean keepShut) {
        ElapsedTime clock = new ElapsedTime();
        return Command.build().requiring(robot.gate)
                .setStart(() -> {
                    robot.shooting = true;
                    clock.reset();
                })
                .setExecute(() -> {
                    boolean late = clock.seconds() >= maxWaitSeconds - (keepShut ? GateConfig.OPEN_SECONDS : 0);
                    boolean ready = robot.readyToShoot() || late;
                    if (!robot.shotGates) {
                        robot.shotGates = ready || !keepShut;
                    } else if (!robot.feeding && (ready || keepShut) && robot.gate.isOpen(robot.nowMs())) {
                        robot.feeding = true;
                        clock.reset();
                    }
                })
                .setDone(() -> robot.feeding && clock.seconds() >= ShotConfig.FEED_SECONDS)
                .setEnd(why -> robot.shooting = robot.shotGates = robot.feeding = false);
    }

    /** Turret and flywheels get ready for our far (or near) cell, also while driving. */
    public Command aimAt(boolean farCell) {
        return instant(() -> { robot.aimAt(farCell); robot.turretStraight = false; });
    }

    // =================================================== driving ===================================================
    /** Drive a route from MatchRoute. Done when the robot is there, or blocked. */
    public Command drive(List<Move> route) {
        return Command.build().requiring(robot.follower)
                .setStart(() -> { path.begin(route); doing = path.name(); })
                .setExecute(path::updateMove)
                .setDone(() -> !path.moving())
                .setEnd(why -> { if (why != EndCondition.NATURALLY) path.stop(); });
    }

    /**
     * For a button: drives there and HOLDS the spot until it is cancelled. The route is worked out from where the robot is
     * {x, y, heading in RED coordinates}, and again if the hive tips on the way (not during a shot).
     */
    public Command driveAndHold(Function<double[], List<Move>> routeFrom) {
        boolean[] forFar = new boolean[1], arrived = new boolean[1];
        Runnable begin = () -> {
            forFar[0] = robot.hive.farUp();
            arrived[0] = false;
            path.begin(routeFrom.apply(MovePaths.redFrame(robot.blue, robot.follower.pose())));
            doing = "driving to: " + path.name() + " (let go to stop)";
        };
        return Command.build().requiring(robot.follower)
                .setStart(begin)
                .setExecute(() -> {
                    if (forFar[0] != robot.hive.farUp() && !robot.shooting) begin.run();
                    if (arrived[0] || !path.updateMove()) return;
                    arrived[0] = true;
                    boolean blocked = path.missedBy() > BLOCKED_IN;
                    robot.rumble(blocked ? 800 : 200);
                    doing = blocked ? "BLOCKED: LET GO, drive around it, then hold again" : "holding: " + path.name() + " (let go to drive)";
                })
                .setDone(() -> false)
                .setEnd(why -> { path.stop(); doing = "driving"; });
    }

    /** Turret straight (TeleOp assumes it starts that way), then into the loading zone. from = where the robot is by plan. */
    public Command park(double[] from) {
        return sequential(instant(() -> robot.turretStraight = true), drive(MatchRoute.toPark(from)));
    }

    // =================================================== collecting ===================================================
    /** Does the steps with the intake running. */
    public Command collect(Command... steps) {
        return sequential(instant(() -> robot.intakeOn = true), sequential(steps), instant(() -> robot.intakeOn = false));
    }

    /** The whole rear FLOWER pickup, from anywhere on the far wall. The arm only moves clear of the wall. */
    public Command flower(double[] from) {
        return sequential(
                drive(MatchRoute.toFlower(from)),
                flowerArm(true),
                collect(drive(MatchRoute.INTO_FLOWER),
                        nudge(FieldConfig.FLOWER_NUDGE, 0.3),   // left
                        nudge(FieldConfig.FLOWER_IN, 0.3),      // back right
                        waitSeconds(AutoConfig.FLOWER_DWELL_SECONDS, "collecting from the flower"),
                        drive(MatchRoute.OUT_OF_FLOWER)),
                flowerArm(false));
    }

    private Command nudge(double[] to, double seconds) {
        return sequential(instant(() -> robot.follower.hold(MovePaths.pose(robot.blue, to))),
                waitSeconds(seconds, "nudging in the flower"));
    }

    public Command flowerArm(boolean down) {
        return sequential(instant(() -> robot.flowerArm.setDown(down)),
                waitSeconds(FlowerArmConfig.MOVE_SECONDS, down ? "lower flower arm" : "raise flower arm"));
    }

    // =================================================== waiting ===================================================
    public Command waitSeconds(double seconds, String label) {
        ElapsedTime clock = new ElapsedTime();
        return Command.build().setStart(() -> { clock.reset(); doing = label; }).setDone(() -> clock.seconds() >= seconds);
    }

    /** Until the camera sees our far cell up, or the time is over. Afterwards robot.hive.farUp() has the answer. */
    public Command waitForTip(double maxSeconds) {
        ElapsedTime clock = new ElapsedTime();
        return Command.build()
                .setStart(() -> { clock.reset(); robot.watchHive = true; doing = "waiting for our partner's tip"; })
                .setDone(() -> robot.hive.farUp() || clock.seconds() >= maxSeconds)
                .setEnd(why -> robot.watchHive = false);
    }
}
