package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.config.GateConfig;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.PinpointCheck;
import org.firstinspires.ftc.teamcode.subsystems.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveCamera;

import java.util.ArrayList;
import java.util.List;

/**
 * ONE OpMode for every bench test. Pick a test with D-pad up/down, press A to run it, BACK to leave it.
 * Each test lives in its own small class at the bottom of this file: copy one to add a test.
 * Run these with the robot RAISED (wheels off the ground) unless the test says otherwise.
 */
@TeleOp(name = "TEST SUITE", group = "9 Tests")
public final class TestSuite extends OpMode {
    private final List<Test> tests = new ArrayList<>();
    private int selected;
    private Test running;
    private boolean prevUp, prevDown, prevA, prevBack;
    private final ElapsedTime clock = new ElapsedTime();

    @Override
    public void init() {
        tests.add(new WheelsTest());
        tests.add(new IntakeTest());
        tests.add(new GateTest());
        tests.add(new LauncherTest());
        tests.add(new TurretTest());
        tests.add(new TurretServoTest());
        tests.add(new CameraTest());
        tests.add(new ShotTableTest());
        tests.add(new OdometryTest());
        clock.reset();
    }

    @Override
    public void loop() {
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down, a = gamepad1.a, back = gamepad1.back;
        if (running == null) {
            if (up && !prevUp) selected = (selected + tests.size() - 1) % tests.size();
            if (down && !prevDown) selected = (selected + 1) % tests.size();
            if (a && !prevA) {
                running = tests.get(selected);
                try { running.start(); } catch (RuntimeException e) { telemetry.addLine("Could not start: " + e.getMessage()); running = null; }
            }
            if (running == null) showMenu();
        } else {
            if (back && !prevBack) { running.stop(); running = null; }
            else {
                telemetry.addLine("TEST: " + running.name() + "   (BACK = leave)");
                telemetry.addLine(running.about());
                telemetry.addLine("");
                running.loop(gamepad1, clock.milliseconds());
            }
        }
        prevUp = up; prevDown = down; prevA = a; prevBack = back;
        telemetry.update();
    }

    private void showMenu() {
        telemetry.addLine("TEST SUITE: D-pad up/down = choose, A = run");
        telemetry.addLine("");
        for (int i = 0; i < tests.size(); i++) {
            telemetry.addLine((i == selected ? ">> " : "   ") + (i + 1) + ". " + tests.get(i).name());
        }
        telemetry.addLine("");
        telemetry.addLine(tests.get(selected).about());
    }

    @Override
    public void stop() {
        if (running != null) running.stop();
    }

    // ============================================== the tests ==============================================
    private abstract class Test {
        abstract String name();
        abstract String about();
        void start() { }
        abstract void loop(Gamepad pad, double nowMs);
        void stop() { }
    }

    /** Each button turns ONE wheel slowly, so you can check its direction and that the name is right. */
    private final class WheelsTest extends Test {
        private DcMotor fl, fr, bl, br;
        String name() { return "Drive wheels"; }
        String about() { return "A = front-left, B = front-right, X = back-left, Y = back-right (hold). Each wheel should turn FORWARD. Robot raised."; }
        void start() {
            fl = hardwareMap.get(DcMotor.class, RobotConfig.FRONT_LEFT_MOTOR);
            fr = hardwareMap.get(DcMotor.class, RobotConfig.FRONT_RIGHT_MOTOR);
            bl = hardwareMap.get(DcMotor.class, RobotConfig.BACK_LEFT_MOTOR);
            br = hardwareMap.get(DcMotor.class, RobotConfig.BACK_RIGHT_MOTOR);
        }
        void loop(Gamepad p, double now) {
            fl.setPower(p.a ? 0.3 : 0); fr.setPower(p.b ? 0.3 : 0); bl.setPower(p.x ? 0.3 : 0); br.setPower(p.y ? 0.3 : 0);
            telemetry.addData("Wheel names", "%s %s %s %s", RobotConfig.FRONT_LEFT_MOTOR, RobotConfig.FRONT_RIGHT_MOTOR,
                    RobotConfig.BACK_LEFT_MOTOR, RobotConfig.BACK_RIGHT_MOTOR);
        }
        void stop() { fl.setPower(0); fr.setPower(0); bl.setPower(0); br.setPower(0); }
    }

    /** Intake in / out, and the steady-speed feed used while shooting. */
    private final class IntakeTest extends Test {
        private Intake intake;
        String name() { return "Intake and feeder"; }
        String about() { return "Right bumper = intake IN, left bumper = OUT, A = feed at ShotConfig.TRANSFER_RPM. Balls must move toward the launcher on IN."; }
        void start() { intake = new Intake(hardwareMap); }
        void loop(Gamepad p, double now) {
            double power = p.right_bumper ? 0.6 : p.left_bumper ? -0.6 : 0.0;
            intake.set(power, p.a ? ShotConfig.TRANSFER_RPM : 0.0);
            intake.read();
            telemetry.addData("Intake RPM", "%.0f / %.0f", intake.rpm1(), intake.rpm2());
        }
        void stop() { intake.stop(); }
    }

    /** Flywheels: pick an RPM, spin up, and see when "at speed" is reached. */
    /** The two gate servos: open / close and check both move the right way. */
    private final class GateTest extends Test {
        private Gate gate;
        private boolean open, prevA;
        String name() { return "Gates"; }
        String about() { return "A = open / close both gates. Closed must hold the balls in; open must let them through. Positions are in config/GateConfig."; }
        void start() { gate = new Gate(hardwareMap); }
        void loop(Gamepad p, double now) {
            if (p.a && !prevA) open = !open;
            prevA = p.a;
            gate.setOpen(open, now);
            telemetry.addData("Gate", open ? (gate.isOpen(now) ? "OPEN" : "opening...") : "CLOSED");
            telemetry.addData("Servos", "%s (right) and %s (left)", GateConfig.RIGHT_SERVO, GateConfig.LEFT_SERVO);
            if (!gate.missing().isEmpty()) telemetry.addLine("!! NOT in the configuration: " + gate.missing());
        }
        void stop() { gate.setOpen(false, 0); }
    }

    private final class LauncherTest extends Test {
        private Launcher launcher;
        private double target = 1700;
        private boolean spinning, prevUp, prevDown, prevA;
        String name() { return "Launcher (flywheels)"; }
        String about() { return "D-pad up/down = target RPM +/- 50, A = spin / stop. Both flywheels should reach the target and say AT SPEED."; }
        void start() { launcher = new Launcher(hardwareMap); }
        void loop(Gamepad p, double now) {
            if (p.dpad_up && !prevUp) target += 50;
            if (p.dpad_down && !prevDown) target = Math.max(0, target - 50);
            if (p.a && !prevA) spinning = !spinning;
            prevUp = p.dpad_up; prevDown = p.dpad_down; prevA = p.a;
            launcher.setRpm(spinning ? target : 0);
            launcher.update(spinning ? target : 0, now);
            telemetry.addData("Target RPM", "%.0f (%s)", target, spinning ? "SPINNING" : "stopped");
            telemetry.addData("Actual RPM", "%.0f / %.0f", launcher.rpm1(), launcher.rpm2());
            telemetry.addData("At speed", launcher.atSpeed(now) ? "YES" : "no");
        }
        void stop() { launcher.stop(); }
    }

    /** The turret by angle, the way the robot uses it. */
    private final class TurretTest extends Test {
        private Turret turret;
        String name() { return "Turret by angle"; }
        String about() { return "Left stick X = angle (-90 right .. +90 left), A = centre. It must turn the right way and be centred at 0."; }
        void start() { turret = new Turret(hardwareMap); }
        void loop(Gamepad p, double now) {
            turret.setAngle(p.a ? 0 : -p.left_stick_x * TurretConfig.LIMIT_DEGREES);
            telemetry.addData("Commanded angle", "%.0f deg", turret.angle());
            telemetry.addData("Servo found", turret.available() ? "yes" : "NO (" + TurretConfig.SERVO0 + ")");
        }
    }

    /** The turret servo by raw position, to find the centre and the real travel. */
    private final class TurretServoTest extends Test {
        private Servo servo;
        private double position = TurretConfig.CENTER_POSITION;
        String name() { return "Turret servo (raw position)"; }
        String about() { return "D-pad left/right = position -/+ 0.01, A = TurretConfig.CENTER_POSITION. Use it to find the centre and the travel. Move SLOWLY."; }
        private boolean prevL, prevR;
        void start() { servo = hardwareMap.get(Servo.class, TurretConfig.SERVO0); servo.setPosition(position); }
        void loop(Gamepad p, double now) {
            if (p.dpad_left && !prevL) position -= 0.01;
            if (p.dpad_right && !prevR) position += 0.01;
            if (p.a) position = TurretConfig.CENTER_POSITION;
            position = Math.max(0, Math.min(1, position));
            prevL = p.dpad_left; prevR = p.dpad_right;
            servo.setPosition(position);
            telemetry.addData("Servo position", "%.2f", position);
        }
    }

    /** What the Limelight sees, and whether it can tell which cell is up. */
    private final class CameraTest extends Test {
        private HiveCamera camera;
        String name() { return "Limelight / HIVE camera"; }
        String about() { return "Point at our HIVE with the NEAR cell up, press X to learn it, then tip it and watch 'Cell up'."; }
        void start() { camera = new HiveCamera(hardwareMap, false); }
        void loop(Gamepad p, double now) {
            camera.update(now, true);
            if (p.x) camera.learnUpCell();
            telemetry.addData("Camera", camera.present() ? "found" : "NOT FOUND (" + RobotConfig.LIMELIGHT + ")");
            telemetry.addData("Tags seen", camera.tagsSeen());
            telemetry.addData("Aim error", "%.1f deg", camera.lastErrorDegrees());
            telemetry.addData("Cell up", camera.upCell());
            telemetry.addData("Status", camera.status());
        }
        void stop() { camera.stop(); }
    }

    /** The shot table as a calculator. */
    private final class ShotTableTest extends Test {
        private double distance = 40;
        private boolean prevUp, prevDown;
        String name() { return "Shot table"; }
        String about() { return "D-pad up/down = distance +/- 1 in. Shows the RPM the robot would use. Add measured points to ShotConfig.POINTS."; }
        void loop(Gamepad p, double now) {
            if (p.dpad_up && !prevUp) distance += 1;
            if (p.dpad_down && !prevDown) distance -= 1;
            prevUp = p.dpad_up; prevDown = p.dpad_down;
            telemetry.addData("Distance", "%.0f in", distance);
            telemetry.addData("RPM", "%.0f", ShotTable.rpm(distance));
        }
    }

    /** Pinpoint status and pose. Push the robot by hand and compare with a tape measure. */
    private final class OdometryTest extends Test {
        private Follower follower;
        private PinpointCheck pinpoint;
        private final ElapsedTime slow = new ElapsedTime();
        String name() { return "Odometry (Pinpoint)"; }
        String about() { return "Push the robot by hand: forward = +x, left = +y, turning left = +heading. A = zero the position."; }
        void start() {
            follower = Constants.create(hardwareMap);
            follower.setPose(new Pose(0, 0, 0));
            pinpoint = new PinpointCheck(hardwareMap);
            pinpoint.refresh();
        }
        void loop(Gamepad p, double now) {
            if (p.a) follower.setPose(new Pose(0, 0, 0));
            follower.update();
            if (slow.seconds() > 0.25) { slow.reset(); pinpoint.refresh(); }
            Pose pose = follower.pose();
            telemetry.addData("Pinpoint", pinpoint.summary());
            telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        }
    }
}
