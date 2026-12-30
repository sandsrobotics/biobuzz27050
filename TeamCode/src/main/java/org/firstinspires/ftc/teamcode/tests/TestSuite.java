package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.camerastream.PanelsCameraStream;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.ZZ.ZZ_CameraStream;
import org.firstinspires.ftc.teamcode.config.FlowerArmConfig;
import org.firstinspires.ftc.teamcode.config.PollenSensorConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.ColorSorter;
import org.firstinspires.ftc.teamcode.config.GateConfig;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.FlowerArm;
import org.firstinspires.ftc.teamcode.subsystems.PinpointCheck;
import org.firstinspires.ftc.teamcode.subsystems.ShotTable;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveCamera;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveWebcam;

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
        tests.add(new ColorSorterTest());
        tests.add(new GateTest());
        tests.add(new LauncherTest());
        tests.add(new FlowerArmTest());
        tests.add(new CameraTest());
        tests.add(new WebcamTest());
        tests.add(new ShotTableTest());
        tests.add(new OdometryTest());
        tests.add(new RangeTest());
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

    /** The two color sensors choose the pollen/nectar position of servo0. */
    private final class ColorSorterTest extends Test {
        private ColorSorter sorter;
        String name() { return "Color sorter"; }
        String about() { return "Read color1/color2; servo0 selects POLLEN or NECTAR. Hold a colored ball in front of each sensor."; }
        void start() { sorter = new ColorSorter(hardwareMap); }
        void loop(Gamepad p, double now) {
            sorter.update();
            telemetry.addData("Top / bottom", "%s / %s", sorter.topSeen(), sorter.bottomSeen());
            telemetry.addData("Diverter", sorter.status());
        }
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

    /** Verify the paired flower pickup servos and their fully-up resting position. */
    private final class FlowerArmTest extends Test {
        private FlowerArm arm;
        private boolean down, prevA;
        String name() { return "Flower pickup arm"; }
        String about() { return "A toggles UP/DOWN together; starts and exits UP. Check servo3B and servo5B move together to the flower pickup positions."; }
        void start() { arm = new FlowerArm(hardwareMap); down = false; }
        void loop(Gamepad p, double now) {
            if (p.a && !prevA) down = !down;
            prevA = p.a;
            arm.setDown(down);
            telemetry.addData("Flower arm", arm.position());
            telemetry.addData("Servos", "%s / %s", FlowerArmConfig.SERVO_3B, FlowerArmConfig.SERVO_5B);
            telemetry.addData("UP positions", "%.3f / %.3f", FlowerArmConfig.SERVO_3B_UP, FlowerArmConfig.SERVO_5B_UP);
            telemetry.addData("DOWN positions", "%.3f / %.3f", FlowerArmConfig.SERVO_3B_DOWN, FlowerArmConfig.SERVO_5B_DOWN);
        }
        void stop() { if (arm != null) arm.setDown(false); }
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

    /** What the webcam sees of the HIVE AprilTags, with the live picture on Panels. Moves nothing. */
    private final class WebcamTest extends Test {
        private static final int STREAM_FPS = 15;
        private HiveWebcam camera;
        private HiveWebcam.Cell cell = HiveWebcam.Cell.SCOREBOARD;
        private boolean blue, prevX, prevY;
        private HiveWebcam.Target last;
        private double lastSeenMs;
        String name() { return "Webcam / AprilTags"; }
        String about() { return "X = scoreboard / audience cell, Y = red / blue. Point the webcam at the HIVE; live picture is on Panels Camera Stream."; }
        void start() { open(); }
        void loop(Gamepad p, double now) {
            if (p.x && !prevX) { cell = HiveWebcam.other(cell); last = null; }
            if (p.y && !prevY) { blue = !blue; close(); open(); }   // the alliance picks the tag IDs
            prevX = p.x; prevY = p.y;
            HiveWebcam.Target t = camera.update(cell);              // null = no new frame or cell not seen
            if (t != null) { last = t; lastSeenMs = now; }
            int first = HiveWebcam.firstTagId(!blue, cell);
            telemetry.addData("Webcam", camera.status());
            telemetry.addData("Looking for", "%s %s cell (tags %d-%d)", blue ? "BLUE" : "RED", cell, first, first + 3);
            telemetry.addData("Tags seen", camera.tagsSeen());
            if (last == null) {
                telemetry.addData("Cell", "not seen yet");
            } else {
                telemetry.addData("Cell", "seen %.1f s ago, %s", (now - lastSeenMs) / 1000.0, last.source);
                telemetry.addData("Bearing (+ = left)", "%.1f deg", last.bearingDeg);
                telemetry.addData("Range", "%.1f in (right %.1f, forward %.1f, up %.1f)",
                        last.rangeIn, last.rightIn, last.forwardIn, last.upIn);
            }
        }
        void stop() { close(); }

        private void open() {
            last = null;
            ZZ_CameraStream stream = new ZZ_CameraStream();
            camera = new HiveWebcam(hardwareMap, !blue, stream);
            if (camera.present()) PanelsCameraStream.INSTANCE.startStream(stream, STREAM_FPS);
        }

        private void close() {
            if (camera == null) return;
            if (camera.present()) PanelsCameraStream.INSTANCE.stopStream();
            camera.close();
            camera = null;
        }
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
        String name() { return "Odometry (Pinpoint)"; }
        String about() { return "Push the robot by hand: forward = +x, left = +y, turning left = +heading. A = zero the position."; }
        void start() {
            follower = Constants.create(hardwareMap);
            follower.setPose(new Pose(0, 0, 0));
            pinpoint = new PinpointCheck(hardwareMap);
        }
        void loop(Gamepad p, double now) {
            if (p.a) follower.setPose(new Pose(0, 0, 0));
            follower.update();
            Pose pose = follower.pose();
            telemetry.addData("Pinpoint", pinpoint.summary());
            telemetry.addData("Pose", "x %.1f  y %.1f  heading %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        }
    }

    /** Distance from the two color sensors' built-in range finders, shown on the two RGB lights. */
    private final class RangeTest extends Test {
        private DistanceSensor top, bottom;
        private Servo leftLed, rightLed;
        String name() { return "Range (color1 / color2) + LEDs"; }
        String about() { return "Ball at the TOP sensor = both lights YELLOW. Also at the BOTTOM sensor = both GREEN. BOTTOM is only read while TOP sees a ball."; }
        void start() {
            top = hardwareMap.tryGet(DistanceSensor.class, RobotConfig.COLOR_SENSOR_TOP);
            bottom = hardwareMap.tryGet(DistanceSensor.class, RobotConfig.COLOR_SENSOR_BOTTOM);
            leftLed = hardwareMap.tryGet(Servo.class, RobotConfig.LEFT_LED);
            rightLed = hardwareMap.tryGet(Servo.class, RobotConfig.RIGHT_LED);
        }
        void loop(Gamepad p, double now) {
            boolean topBall = show("Top " + RobotConfig.COLOR_SENSOR_TOP, top, PollenSensorConfig.TOP_DETECT_CM);
            boolean bottomBall = false;
            if (topBall) {
                bottomBall = show("Bottom " + RobotConfig.COLOR_SENSOR_BOTTOM, bottom, PollenSensorConfig.BOTTOM_DETECT_CM);
            } else {
                telemetry.addData("Bottom " + RobotConfig.COLOR_SENSOR_BOTTOM, "not read (no ball at top)");
            }
            double color = bottomBall ? PollenSensorConfig.LED_GREEN
                    : topBall ? PollenSensorConfig.LED_YELLOW : PollenSensorConfig.LED_OFF;
            light(RobotConfig.LEFT_LED, leftLed, color);
            light(RobotConfig.RIGHT_LED, rightLed, color);
            telemetry.addData("Lights", bottomBall ? "GREEN" : topBall ? "YELLOW" : "off");
        }
        void stop() {
            if (leftLed != null) leftLed.setPosition(PollenSensorConfig.LED_OFF);
            if (rightLed != null) rightLed.setPosition(PollenSensorConfig.LED_OFF);
        }

        /** Shows the distance; true if a ball is closer than detectCm. */
        private boolean show(String name, DistanceSensor sensor, double detectCm) {
            if (sensor == null) {
                telemetry.addData(name, "NOT FOUND (no range sensor of this name in the Robot Configuration)");
                return false;
            }
            double cm = sensor.getDistance(DistanceUnit.CM);
            if (Double.isNaN(cm) || cm >= DistanceSensor.distanceOutOfRange) {
                telemetry.addData(name, "out of range");
                return false;
            }
            telemetry.addData(name, "%.1f cm  (ball if < %.1f)", cm, detectCm);
            return cm < detectCm;
        }

        private void light(String name, Servo led, double color) {
            if (led == null) telemetry.addData(name, "LIGHT NOT FOUND (configure it as a Servo)");
            else led.setPosition(color);
        }
    }
}
