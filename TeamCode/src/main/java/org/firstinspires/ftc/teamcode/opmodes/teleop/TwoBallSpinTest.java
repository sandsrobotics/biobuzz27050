package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.camerastream.PanelsCameraStream;
import com.bylazar.gamepad.GamepadManager;
import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import android.graphics.Color;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.ZZ.ZZ_CameraStream;
import org.firstinspires.ftc.teamcode.ZZ.ZZ_ServoSSR;
import org.firstinspires.ftc.teamcode.config.GateConfig;
import org.firstinspires.ftc.teamcode.config.ColorSorterConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.ColorSorter;
import org.firstinspires.ftc.teamcode.subsystems.ColorSorter.Seen;
import org.firstinspires.ftc.vision.VisionPortal;

import android.util.Size;

/**
 * Bench test: turn one motor on/off and set its target RPM from the Driver Station gamepad.
 *
 * Controls (gamepad1, or a controller connected via the Panels Gamepad page):
 *   left stick  - drive forward / back and strafe
 *   right stick X - turn
 *   A           - toggle motor on / off
 *   dpad up/down    - target RPM +/- 100
 *   dpad right/left - target RPM +/- 10
 *   X           - toggle MOTOR_IN on / off (starts off)
 *   Y           - toggle MOTOR_TRANS on / off (starts off)
 *   B           - hold to open the gate (gateServoR and gateServoL), release to close
 *   left bumper / left trigger   - MOTOR_IN RPM +/- 50
 *   right bumper / right trigger - MOTOR_TRANS RPM +/- 50
 *   start       - tap to pause all motors, tap again to resume
 *   back        - tap to stop and zero all targets, tap again to restore them
 *
 * Color sensors: REV Color Sensor V3 devices configured as "color1" and "color2". Servo 0 is
 * configured as "servo0". Yellow (pollen) -> POLLEN_POS; blue or red (nectar) -> NECTAR_POS;
 * any other reading leaves the servo where it was.
 *
 * Edit MOTOR_NAME and TICKS_PER_REV below to match the motor under test.
 */

@Configurable
@TeleOp(name = "Two Ball Spin", group = "Test")
public class TwoBallSpinTest extends LinearOpMode {

    static final String MOTORLAUNCHA = RobotConfig.LAUNCHER_MOTOR_1;
    static final String MOTORLAUNCHB = RobotConfig.LAUNCHER_MOTOR_2;
    static final String MOTOR_IN = RobotConfig.INTAKE_MOTOR_1;
    static final String MOTOR_TRANS = RobotConfig.INTAKE_MOTOR_2;
    // Encoder ticks per rev and max RPM for the 1150 RPM motors (MOTOR_IN, MOTOR_TRANS)
    static final double TICKS_PER_REV_1150 = RobotConfig.INTAKE_TICKS_PER_REV;
    static final double MAX_RPM_1150 = 1150;
    static final int INITIAL_RPM_LAUNCH = 1650;
    static final int INITIAL_RPM_INTAKE = 400;
    static final int INITIAL_RPM_TRANSFER = 500;
    static final int STEP_1150 = 50;
    // Encoder ticks per output-shaft revolution (28 = bare goBILDA 6000 RPM motor)
    static final double TICKS_PER_REV = RobotConfig.LAUNCHER_TICKS_PER_REV;
    // Approximate no-load max RPM; the target is clamped to this
    static final double MAX_RPM = 6000;

    // Color sensor (I2C bus 1) and servo (servo port 0) configuration names
    static final String COLOR_1_NAME = RobotConfig.COLOR_SENSOR_TOP;
    static final String COLOR_2_NAME = RobotConfig.COLOR_SENSOR_BOTTOM;
    // Webcam configuration name; streamed to the Panels Camera Stream page
    static final String WEBCAM_NAME = RobotConfig.WEBCAM;
    static final int CAMERA_STREAM_FPS = 15;

    static final String SERVO_NAME = RobotConfig.COLOR_SORTER_SERVO;
    static final String RIGHT_GATE = GateConfig.RIGHT_SERVO;
    static final String LEFT_GATE = GateConfig.LEFT_SERVO;

    // Time (ms) for the servo to travel its full range, used by ZZ_ServoSSR to estimate move completion
    static final int SERVO_SWEEP_MS = 1000;  // TBD
    static final int GATE_SWEEP_MS = 1000;  // TBD

    // servo positions (0..1) - tune on the robot
    static final double POLLEN_POS = ColorSorterConfig.POLLEN_POSITION;
    static final double NECTAR_POS = ColorSorterConfig.NECTAR_POSITION;

    // servo positions (2,3) Right and Left gate
    static final double RIGHT_GATE_OPEN = GateConfig.RIGHT_OPEN;
    static final double RIGHT_GATE_CLOSED = GateConfig.RIGHT_CLOSED;
    static final double LEFT_GATE_OPEN = GateConfig.LEFT_OPEN;
    static final double LEFT_GATE_CLOSED = GateConfig.LEFT_CLOSED;

    // Color classification (hue in degrees, 0-360). Tune on the robot.
    static final float MIN_SATURATION = ColorSorterConfig.MIN_SATURATION;
    static final float MIN_VALUE = ColorSorterConfig.MIN_VALUE;
    static final float YELLOW_MIN = ColorSorterConfig.YELLOW_MIN, YELLOW_MAX = ColorSorterConfig.YELLOW_MAX;
    static final float BLUE_MIN = ColorSorterConfig.BLUE_MIN, BLUE_MAX = ColorSorterConfig.BLUE_MAX;
    static final float RED_MAX = ColorSorterConfig.RED_MAX, RED_MIN = ColorSorterConfig.RED_MIN;

    static final int COLOR_LOOP_INTERVAL = ColorSorterConfig.LOOP_INTERVAL;

    static final int LARGE_STEP = 100;
    static final int SMALL_STEP = 10;
    public static PIDFCoefficients launchSpinPID = new PIDFCoefficients(
            ShotConfig.LAUNCHER_P, ShotConfig.LAUNCHER_I, ShotConfig.LAUNCHER_D, ShotConfig.LAUNCHER_F);

    @Override
    public void runOpMode() {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, MOTORLAUNCHA);
//        motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        motor.setDirection(DcMotorEx.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        motor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, launchSpinPID);

        DcMotorEx motor1 = hardwareMap.get(DcMotorEx.class, MOTORLAUNCHB);
//        motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        motor1.setDirection(DcMotorEx.Direction.FORWARD);
        motor1.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        motor1.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        motor1.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, launchSpinPID);

        DcMotorEx motorIn = hardwareMap.get(DcMotorEx.class, MOTOR_IN);
        motorIn.setDirection(DcMotorEx.Direction.FORWARD);
        motorIn.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        motorIn.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        DcMotorEx motorTrans = hardwareMap.get(DcMotorEx.class, MOTOR_TRANS);
        motorTrans.setDirection(DcMotorEx.Direction.REVERSE);
        motorTrans.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        motorTrans.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        NormalizedColorSensor colorSensorTop = hardwareMap.get(NormalizedColorSensor.class, COLOR_1_NAME);
        NormalizedColorSensor colorSensorBottom = hardwareMap.get(NormalizedColorSensor.class, COLOR_2_NAME);
        colorSensorTop.setGain(2);
        colorSensorBottom.setGain(2);
        ZZ_ServoSSR servo = new ZZ_ServoSSR(hardwareMap.get(Servo.class, SERVO_NAME))
                .setSweepTime(SERVO_SWEEP_MS);
        ZZ_ServoSSR gateServoR = new ZZ_ServoSSR(hardwareMap.get(Servo.class, RIGHT_GATE))
                .setSweepTime(GATE_SWEEP_MS);
        ZZ_ServoSSR gateServoL = new ZZ_ServoSSR(hardwareMap.get(Servo.class, LEFT_GATE))
                .setSweepTime(GATE_SWEEP_MS);

        Follower follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));

        String servoState = "unset";
        Seen seenTop = Seen.NONE;
        Seen seenBottom = Seen.NONE;
        float[] hsvTop = new float[3];
        float[] hsvBot = new float[3];
        int loopCount = 0;

        boolean on = false;
        boolean reversed = true;
        boolean gateOpen = false;  // commanded closed at start
        int targetRpm = INITIAL_RPM_LAUNCH;
        int inRpm = INITIAL_RPM_INTAKE;
        int transRpm = INITIAL_RPM_TRANSFER;
        boolean inOn = false, transOn = false;
        boolean pX = false, pY = false, pStart = false;
        boolean paused = false;
        boolean pBack = false, zeroed = false, sOn = false, sInOn = false, sTransOn = false;
        int sTarget = 0, sIn = 0, sTrans = 0;
        boolean pLB = false, pRB = false, pLT = false, pRT = false;

        // previous button states for edge detection
        boolean pA = false, pUp = false, pDown = false, pLeft = false, pRight = false;

        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
        GamepadManager panelsPad1 = PanelsGamepad.INSTANCE.getFirstManager();

        ZZ_CameraStream cameraStream = new ZZ_CameraStream();
        VisionPortal portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, WEBCAM_NAME))
                .setCameraResolution(new Size(640, 480))
                .addProcessor(cameraStream)
                .build();
        PanelsCameraStream.INSTANCE.startStream(cameraStream, CAMERA_STREAM_FPS);

        telemetry.addLine("Motor RPM Test: press START");
        telemetry.addData("Motor0", MOTORLAUNCHA);
        telemetry.addData("Motor1", MOTORLAUNCHB);
        telemetry.addData("MotorIn", MOTOR_IN);
        telemetry.addData("MotorTrans", MOTOR_TRANS);
        telemetry.update();

        waitForStart();
        gateServoR.setPosition(RIGHT_GATE_CLOSED);
        gateServoL.setPosition(LEFT_GATE_CLOSED);

        while (opModeIsActive()) {
            // Combine the Driver Station gamepad with the Panels (browser) gamepad
            Gamepad pad1 = panelsPad1.asCombinedFTCGamepad(gamepad1);
            // Robot-centric drive, same stick mapping as BioBuzzDriveTeleOp; START pause stops it too
            double forward = paused ? 0.0 : applyDeadband(-pad1.left_stick_y);
            double strafe = paused ? 0.0 : applyDeadband(-pad1.left_stick_x);
            double turn = paused ? 0.0 : applyDeadband(-pad1.right_stick_x);
            follower.manual(forward, strafe, turn);
            follower.update();

            boolean a = pad1.a, b = pad1.b;
            boolean up = pad1.dpad_up, down = pad1.dpad_down;
            boolean left = pad1.dpad_left, right = pad1.dpad_right;

            if (a && !pA) on = !on;
            boolean x = pad1.x, y = pad1.y;
            if (x && !pX) inOn = !inOn;
            if (y && !pY) transOn = !transOn;
            pX = x; pY = y;
            boolean start = pad1.start;
            if (start && !pStart) paused = !paused;
            pStart = start;
            if (b != gateOpen) {  // open only while B is held
                gateOpen = b;
                gateServoR.setPosition(gateOpen ? RIGHT_GATE_OPEN : RIGHT_GATE_CLOSED);
                gateServoL.setPosition(gateOpen ? LEFT_GATE_OPEN : LEFT_GATE_CLOSED);
            }
            if (up && !pUp) targetRpm += LARGE_STEP;
            if (down && !pDown) targetRpm -= LARGE_STEP;
            if (right && !pRight) targetRpm += SMALL_STEP;
            if (left && !pLeft) targetRpm -= SMALL_STEP;
            boolean lb = pad1.left_bumper, rb = pad1.right_bumper;
            boolean lt = pad1.left_trigger > 0.5, rt = pad1.right_trigger > 0.5;
            if (lb && !pLB) inRpm += STEP_1150;
            if (lt && !pLT) inRpm -= STEP_1150;
            if (rb && !pRB) transRpm += STEP_1150;
            if (rt && !pRT) transRpm -= STEP_1150;
            pLB = lb; pLT = lt; pRB = rb; pRT = rt;
            boolean back = pad1.back;
            if (back && !pBack) {
                if (!zeroed) {
                    sOn = on; sInOn = inOn; sTransOn = transOn;
                    sTarget = targetRpm; sIn = inRpm; sTrans = transRpm;
                    on = false; inOn = false; transOn = false;
                    targetRpm = 0; inRpm = 0; transRpm = 0;
                } else {
                    on = sOn; inOn = sInOn; transOn = sTransOn;
                    targetRpm = sTarget; inRpm = sIn; transRpm = sTrans;
                }
                zeroed = !zeroed;
            }
            pBack = back;
            pA = a; pUp = up; pDown = down; pLeft = left; pRight = right;

            targetRpm = (int) Math.max(0, Math.min(MAX_RPM, targetRpm));
            inRpm = (int) Math.max(0, Math.min(MAX_RPM_1150, inRpm));
            transRpm = (int) Math.max(0, Math.min(MAX_RPM_1150, transRpm));

            if (paused) {
                motor.setPower(0);
                motor1.setPower(0);
                motorIn.setPower(0);
                motorTrans.setPower(0);
            } else {
            if (on) {
                motor.setVelocity(targetRpm * TICKS_PER_REV / 60.0);
                motor1.setVelocity(targetRpm * TICKS_PER_REV / 60.0);
            } else {
                motor.setPower(0);
                motor1.setPower(0);
            }
            if (inOn) motorIn.setVelocity(inRpm * TICKS_PER_REV_1150 / 60.0);
            else motorIn.setPower(0);
            if (transOn) motorTrans.setVelocity(transRpm * TICKS_PER_REV_1150 / 60.0);
            else motorTrans.setPower(0);
            }

            // Color -> servo. I2C reads are slow, so only read every COLOR_LOOP_INTERVAL loops,
            // If nothing recognizable is seen, leave the servo as it was.
            loopCount++;
            if (loopCount % COLOR_LOOP_INTERVAL == 0) {
                NormalizedRGBA rgba = colorSensorTop.getNormalizedColors();
                Color.colorToHSV(rgba.toColor(), hsvTop);
                seenTop = classify(hsvTop,seenTop);
                rgba = colorSensorBottom.getNormalizedColors();
                Color.colorToHSV(rgba.toColor(), hsvBot);
                seenBottom = classify(hsvBot,seenBottom);
                if (seenTop == Seen.NECTAR || seenBottom == Seen.NECTAR) {
                    servo.setPosition(NECTAR_POS);
                    servoState = "NECTAR";
                } else if (seenTop == Seen.POLLEN || seenBottom == Seen.POLLEN) {
                    servo.setPosition(POLLEN_POS);
                    servoState = "POLLEN";
                }
            }

//            telemetry.addLine("=== Motor RPM Test ===");
            telemetry.addLine("A: launcher on/off | dpad U/D +-100, R/L +-10");
            telemetry.addLine("X: intake on/off | LB/LT: intake RPM +50/-50 ");
            telemetry.addLine("Y: transfer on/off | RB/RT: transfer RPM +50/-50");
            telemetry.addData("Hold B to open gate", gateOpen ? "OPEN" : "CLOSED");
            telemetry.addLine("START = pause all | BACK = stop all");
            telemetry.addLine("-----------------------------------------");
            telemetry.addData("Paused", paused ? "PAUSED (tap START to resume)" : "no");
            telemetry.addData("State", on ? "ON" : "OFF");
//            telemetry.addData("Direction", reversed ? "REVERSE" : "FORWARD");
            telemetry.addData("Target RPM", targetRpm);
            telemetry.addData("Actual RPM front", "%.0f", Math.abs(motor.getVelocity()) * 60.0 / TICKS_PER_REV);
            telemetry.addData("Actual RPM back", "%.0f", Math.abs(motor1.getVelocity()) * 60.0 / TICKS_PER_REV);
            telemetry.addData("Intake (X)", inOn ? "ON" : "OFF");
            telemetry.addData("Trans (Y)", transOn ? "ON" : "OFF");
            telemetry.addData("Gate (B)", gateOpen ? "OPEN" : "CLOSED");
            telemetry.addData("Target RPM Intake", inRpm);
            telemetry.addData("Actual RPM Intake", "%.0f", Math.abs(motorIn.getVelocity()) * 60.0 / TICKS_PER_REV_1150);
            telemetry.addData("Target RPM Trans", transRpm);
            telemetry.addData("Actual RPM Trans", "%.0f", Math.abs(motorTrans.getVelocity()) * 60.0 / TICKS_PER_REV_1150);
//            telemetry.addData("Ticks/rev", TICKS_PER_REV);
            telemetry.addData("HSV Top", "%.0f / %.2f / %.2f", hsvTop[0], hsvTop[1], hsvTop[2]);
            telemetry.addData("Color Top", seenTop);
            telemetry.addData("----------------------",0);
            telemetry.addData("HSV Bot", "%.0f / %.2f / %.2f", hsvBot[0], hsvBot[1], hsvBot[2]);
            telemetry.addData("Color Bot", seenBottom);
            telemetry.addData("Servo set to", servoState + (servo.isDone() ? " (done)" : " (moving)"));
            telemetry.update();

            double actualRpm = Math.abs(motor.getVelocity()) * 60.0 / TICKS_PER_REV;
            panels.debug("State: " + (on ? "ON" : "OFF"));
            panels.addData("Target RPM", targetRpm);   // addData values are graphable
            panels.debug(String.format("Actual RPM: %.0f",actualRpm));
            panels.debug("Color top: " + seenTop + ", bottom: " + seenBottom);
            panels.debug(String.format("HSV Top: %.0f / %.2f / %.2f", hsvTop[0], hsvTop[1], hsvTop[2]));
            panels.debug(String.format("HSV Bot: %.0f / %.2f / %.2f", hsvBot[0], hsvBot[1], hsvBot[2]));
            panels.update();
        }

        PanelsCameraStream.INSTANCE.stopStream();
        portal.close();
        follower.stop();
        motor.setPower(0);
        motor1.setPower(0);
        motorIn.setPower(0);
        motorTrans.setPower(0);
    }

    private static double applyDeadband(double input) {
        return Math.abs(input) < RobotConfig.TELEOP_STICK_DEADBAND ? 0.0 : input;
    }

    static Seen classify(float[] hsv, Seen seen) { return ColorSorter.classify(hsv, seen); }
}
