package org.firstinspires.ftc.teamcode.opmode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.camerastream.PanelsCameraStream;
import com.bylazar.gamepad.GamepadManager;
import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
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
import org.firstinspires.ftc.vision.VisionPortal;

import android.util.Size;

/**
 * Bench test: turn one motor on/off and set its target RPM from the Driver Station gamepad.
 *
 * Controls (gamepad1, or a controller connected via the Panels Gamepad page):
 *   A           - toggle motor on / off
 *   dpad up/down    - target RPM +/- 100
 *   dpad right/left - target RPM +/- 10
 *   B           - reverse direction
 *   back        - stop and reset target to 0
 *
 * Color sensor: REV Color Sensor V3 on I2C bus 1, configured as "color". Servo 0 is
 * configured as "servo0". Yellow (pollen) -> POLLEN_POS; blue or red (nectar) -> NECTAR_POS;
 * any other reading leaves the servo where it was.
 *
 * Edit MOTOR_NAME and TICKS_PER_REV below to match the motor under test.
 */

@Configurable
@TeleOp(name = "Two Ball Spin", group = "Test")
public class TwoBallSpinTest extends LinearOpMode {

    static final String MOTOR0_NAME = "motor0";
    static final String MOTOR1_NAME = "motor1";
    // Encoder ticks per output-shaft revolution (28 = bare goBILDA 6000 RPM motor)
    static final double TICKS_PER_REV = 28.0;
    // Approximate no-load max RPM; the target is clamped to this
    static final double MAX_RPM = 6000;

    // Color sensor (I2C bus 1) and servo (servo port 0) configuration names
    static final String COLOR_1_NAME = "color1";
    static final String COLOR_2_NAME = "color2";
    // Webcam configuration name; streamed to the Panels Camera Stream page
    static final String WEBCAM_NAME = "Webcam 1";
    static final int CAMERA_STREAM_FPS = 15;

    static final String SERVO_NAME = "servo0";

    // Time (ms) for the servo to travel its full range, used by ZZ_ServoSSR to estimate move completion
    static final int SERVO_SWEEP_MS = 1000;  // TBD

    // TBD servo positions (0..1) - tune on the robot
    static final double POLLEN_POS = 0.684;
    static final double NECTAR_POS = 0.360;  // TBD

    // Color classification (hue in degrees, 0-360). Tune on the robot.
    static final float MIN_SATURATION = 0.4f;  // below this the reading is treated as "no color"
    static final float MIN_VALUE = 0.05f;      // below this (too dark / nothing in view) = none
    static final float YELLOW_MIN = 61, YELLOW_MAX = 90;
    static final float BLUE_MIN = 190, BLUE_MAX = 260;
    static final float RED_MAX = 50, RED_MIN = 15;  // red wraps around 0

    static final int COLOR_LOOP_INTERVAL = 10;  // read the color sensor every Nth loop

    enum Seen { POLLEN, NECTAR, NONE }

    static final int LARGE_STEP = 100;
    static final int SMALL_STEP = 10;
    public static PIDFCoefficients launchSpinPID = new PIDFCoefficients(100,0,0,12.4);

    @Override
    public void runOpMode() {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, MOTOR0_NAME);
//        motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        motor.setDirection(DcMotorEx.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        motor.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, launchSpinPID);

        DcMotorEx motor1 = hardwareMap.get(DcMotorEx.class, MOTOR1_NAME);
//        motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        motor1.setDirection(DcMotorEx.Direction.FORWARD);
        motor1.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        motor1.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        motor1.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER, launchSpinPID);

        NormalizedColorSensor colorSensorTop = hardwareMap.get(NormalizedColorSensor.class, COLOR_1_NAME);
        NormalizedColorSensor colorSensorBottom = hardwareMap.get(NormalizedColorSensor.class, COLOR_2_NAME);
        colorSensorTop.setGain(2);
        colorSensorBottom.setGain(2);
        ZZ_ServoSSR servo = new ZZ_ServoSSR(hardwareMap.get(Servo.class, SERVO_NAME))
                .setSweepTime(SERVO_SWEEP_MS);
        String servoState = "unset";
        Seen seenTop = Seen.NONE;
        Seen seenBottom = Seen.NONE;
        float[] hsvTop = new float[3];
        float[] hsvBot = new float[3];
        int loopCount = 0;

        boolean on = false;
        boolean reversed = true;
        int targetRpm = 1700;

        // previous button states for edge detection
        boolean pA = false, pB = false, pUp = false, pDown = false, pLeft = false, pRight = false;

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
        telemetry.addData("Motor0", MOTOR0_NAME);
        telemetry.addData("Motor1", MOTOR1_NAME);
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Combine the Driver Station gamepad with the Panels (browser) gamepad
            Gamepad pad1 = panelsPad1.asCombinedFTCGamepad(gamepad1);
            boolean a = pad1.a, b = pad1.b;
            boolean up = pad1.dpad_up, down = pad1.dpad_down;
            boolean left = pad1.dpad_left, right = pad1.dpad_right;

            if (a && !pA) on = !on;
//            if (b && !pB) {
//                reversed = !reversed;
//                motor.setDirection(reversed ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);
//            }
            if (up && !pUp) targetRpm += LARGE_STEP;
            if (down && !pDown) targetRpm -= LARGE_STEP;
            if (right && !pRight) targetRpm += SMALL_STEP;
            if (left && !pLeft) targetRpm -= SMALL_STEP;
            if (pad1.back) {
                on = false;
                targetRpm = 0;
            }
            pA = a; pB = b; pUp = up; pDown = down; pLeft = left; pRight = right;

            targetRpm = (int) Math.max(0, Math.min(MAX_RPM, targetRpm));

            if (on) {
                motor.setVelocity(targetRpm * TICKS_PER_REV / 60.0);
                motor1.setVelocity(targetRpm * TICKS_PER_REV / 60.0);
            } else {
                motor.setPower(0);
                motor1.setPower(0);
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

            telemetry.addLine("=== Motor RPM Test ===");
            telemetry.addLine("A on/off | dpad U/D +-100, R/L +-10 | back stop");
            telemetry.addData("State", on ? "ON" : "OFF");
//            telemetry.addData("Direction", reversed ? "REVERSE" : "FORWARD");
            telemetry.addData("Target RPM", targetRpm);
            telemetry.addData("Actual RPM front", "%.0f", Math.abs(motor.getVelocity()) * 60.0 / TICKS_PER_REV);
            telemetry.addData("Actual RPM back", "%.0f", Math.abs(motor1.getVelocity()) * 60.0 / TICKS_PER_REV);
            telemetry.addData("Ticks/rev", TICKS_PER_REV);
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
        motor.setPower(0);
    }

    static Seen classify(float[] hsv, Seen seen) {
        float h = hsv[0], sat = hsv[1], val = hsv[2];
        if (sat > MIN_SATURATION) {
            if (h >= YELLOW_MIN && h <= YELLOW_MAX) return Seen.POLLEN;
            if (h >= BLUE_MIN && h <= BLUE_MAX) return Seen.NECTAR;
            if (h <= RED_MAX && h >= RED_MIN) return Seen.NECTAR;
        } else return Seen.NONE;
        return seen;
    }
}
