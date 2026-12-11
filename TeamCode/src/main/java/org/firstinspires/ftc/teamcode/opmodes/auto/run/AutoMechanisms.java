package org.firstinspires.ftc.teamcode.opmodes.auto.run;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.RobotConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.route.Mech;
import org.firstinspires.ftc.teamcode.subsystems.AuxiliaryMotors;
import org.firstinspires.ftc.teamcode.subsystems.LauncherSpeed;

import java.util.Locale;

/**
 * Turns the route's {@link Mech} flags into launcher / intake commands. Call {@link #apply} every
 * loop; the motors are only re-commanded when the value actually changes (see AuxiliaryMotors), and
 * the launcher is only read back while a shot is waiting for the launcher to spin up.
 */
final class AutoMechanisms {
    private final AuxiliaryMotors motors;
    private final ElapsedTime launcherSpin = new ElapsedTime();
    private final ElapsedTime feedWait = new ElapsedTime();
    private final ElapsedTime rpmPoll = new ElapsedTime();
    private boolean wasLaunching;
    private boolean wasFeeding;
    private double rpm1, rpm2;
    private boolean haveRpm;
    private double launcherRpm;
    private double intakePower;
    private String feedState = "off";

    AutoMechanisms(HardwareMap hardwareMap) {
        motors = new AuxiliaryMotors(hardwareMap);
        motors.stop();
    }

    void apply(int flags, Pose robotPose) {
        boolean launching = (flags & Mech.LAUNCH) != 0;
        boolean feeding = launching && (flags & Mech.FEED) != 0;
        if (launching && !wasLaunching) launcherSpin.reset();
        if (feeding && !wasFeeding) {
            feedWait.reset();
            rpmPoll.reset();
            haveRpm = false;
        }
        wasLaunching = launching;
        wasFeeding = feeding;

        launcherRpm = launching ? shotRpm(robotPose) : 0.0;
        intakePower = intakePower(flags, feeding);
        motors.setMechanism(launcherRpm, intakePower);
    }

    void stop() {
        wasLaunching = false;
        wasFeeding = false;
        launcherRpm = 0.0;
        intakePower = 0.0;
        feedState = "off";
        motors.stop();
    }

    double targetRpm() { return launcherRpm; }

    double intakePower() { return intakePower; }

    /** Why the feed is (not) running, for the dashboard. */
    String feedState() { return feedState; }

    /** Launcher encoder RPMs and intake powers as read back from the hardware (costs hub reads). */
    String actualSummary() { return motors.speedSummary(); }

    private double intakePower(int flags, boolean feeding) {
        if ((flags & Mech.INTAKE) != 0) {
            feedState = "off";
            return RobotConfig.AUTO_DEFAULT_INTAKE_POWER;
        }
        if (feeding) {
            if (readyToFeed()) return RobotConfig.AUTO_FEED_POWER;
            return 0.0;
        }
        feedState = "off";
        if ((flags & Mech.PLACE) != 0) return RobotConfig.AUTO_PLACEMENT_INTAKE_POWER;
        return 0.0;
    }

    /**
     * Feed once the launcher has had its minimum spin-up AND both motors are near the target speed,
     * or once we have waited AUTO_FEED_MAX_WAIT_SECONDS (a launcher that never reaches speed must
     * not silently block every shot).
     */
    private boolean readyToFeed() {
        if (launcherSpin.seconds() < RobotConfig.AUTO_SHOOTER_SPINUP_SECONDS) {
            feedState = "spinning up";
            return false;
        }
        if (!haveRpm || rpmPoll.seconds() >= RobotConfig.AUTO_LAUNCHER_POLL_SECONDS) {
            rpm1 = Math.abs(motors.launcherRpm1());   // abs: only the speed matters, not the sign
            rpm2 = Math.abs(motors.launcherRpm2());
            rpmPoll.reset();
            haveRpm = true;
        }
        double needed = launcherRpm * RobotConfig.AUTO_LAUNCHER_READY_FRACTION;
        if (rpm1 >= needed && rpm2 >= needed) {
            feedState = "feeding";
            return true;
        }
        if (feedWait.seconds() >= RobotConfig.AUTO_FEED_MAX_WAIT_SECONDS) {
            feedState = "feeding (launcher slow; timed out)";
            return true;
        }
        feedState = String.format(Locale.US, "waiting for RPM %.0f/%.0f of %.0f", rpm1, rpm2, needed);
        return false;
    }

    /** Distance-based shot speed, snapped to a step so it is not re-sent on every tiny pose change. */
    private static double shotRpm(Pose pose) {
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y())) return 0.0;
        double distance = Math.hypot(pose.x() - RobotConfig.FIELD_CENTER_X,
                pose.y() - RobotConfig.FIELD_CENTER_Y);
        double rpm = LauncherSpeed.targetRpmForDistance(distance);
        double step = RobotConfig.AUTO_LAUNCHER_RPM_STEP;
        return step > 0.0 ? Math.round(rpm / step) * step : rpm;
    }
}
