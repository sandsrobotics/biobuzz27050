package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.RobotConfig;

/**
 * Dead-man controls for checking either intake motor or the pair.
 *
 * Direction convention ("forward" = intake): INTAKE_MOTOR_1 (motor2B) is commanded NEGATIVE and
 * INTAKE_MOTOR_2 (motor3B) is commanded POSITIVE, everywhere in this OpMode. Reverse flips both.
 * Flip a sign constant below if a motor physically spins the wrong way on the robot.
 */
@TeleOp(name = "Intake Pair Test", group = "BioBuzz Test")
public final class IntakePairTestTeleOp extends OpMode {
    // Commanded sign of each motor when running "forward" (intake).
    private static final double INTAKE_1_SIGN = -1.0;   // motor2B: negative
    private static final double INTAKE_2_SIGN = +1.0;   // motor3B: positive

    // D-pad can raise the test power up to this. 1.0 = 100%.
    private static final double MAX_POWER = 1.0;
    // Holding a trigger runs the pair at this power no matter what the D-pad is set to.
    private static final double FULL_POWER = 1.0;

    private DcMotorEx intake1;
    private DcMotorEx intake2;
    private double testPower = RobotConfig.INTAKE_TEST_DEFAULT_POWER;
    private boolean previousPowerUp;
    private boolean previousPowerDown;
    private String mode = "stopped";

    @Override
    public void init() {
        intake1 = hardwareMap.get(DcMotorEx.class, RobotConfig.INTAKE_MOTOR_1);
        intake2 = hardwareMap.get(DcMotorEx.class, RobotConfig.INTAKE_MOTOR_2);
        prepare(intake1);
        prepare(intake2);
        showTelemetry(0.0, 0.0);
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_up && !previousPowerUp) {
            testPower = Math.min(MAX_POWER, testPower + RobotConfig.INTAKE_TEST_POWER_STEP);
        }
        if (gamepad1.dpad_down && !previousPowerDown) {
            testPower = Math.max(0.0, testPower - RobotConfig.INTAKE_TEST_POWER_STEP);
        }
        previousPowerUp = gamepad1.dpad_up;
        previousPowerDown = gamepad1.dpad_down;

        boolean triggerForward = gamepad1.right_trigger > 0.5;
        boolean triggerReverse = gamepad1.left_trigger > 0.5;

        // Each branch picks a direction (+1 intake / -1 reverse) and a power; the signs are applied once below.
        double direction1 = 0.0;
        double direction2 = 0.0;
        double power = testPower;
        if (triggerForward != triggerReverse) {
            // Trigger: the pair at FULL_POWER (motor2B -100%, motor3B +100% for forward).
            double dir = triggerForward ? 1.0 : -1.0;
            direction1 = dir;
            direction2 = dir;
            power = FULL_POWER;
            mode = triggerForward ? "PAIR forward, full power" : "PAIR reverse, full power";
        } else if (triggerForward && triggerReverse) {
            mode = "both triggers: stopped";
        } else if (gamepad1.right_bumper && gamepad1.left_bumper) {
            mode = "both bumpers: stopped";
        } else if (gamepad1.right_bumper || gamepad1.left_bumper) {
            double dir = gamepad1.right_bumper ? 1.0 : -1.0;
            direction1 = dir;
            direction2 = dir;
            mode = gamepad1.right_bumper ? "PAIR forward, test power" : "PAIR reverse, test power";
        } else {
            direction1 = heldDirection(gamepad1.a, gamepad1.b);
            direction2 = heldDirection(gamepad1.x, gamepad1.y);
            mode = direction1 != 0.0 || direction2 != 0.0 ? "single motor" : "stopped";
        }

        double power1 = clip(INTAKE_1_SIGN * direction1 * power);
        double power2 = clip(INTAKE_2_SIGN * direction2 * power);
        intake1.setPower(power1);
        intake2.setPower(power2);
        showTelemetry(power1, power2);
    }

    @Override
    public void stop() {
        if (intake1 != null) intake1.setPower(0.0);
        if (intake2 != null) intake2.setPower(0.0);
    }

    private void prepare(DcMotorEx motor) {
        motor.setPower(0.0);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** +1 forward, -1 reverse, 0 for none or both held. */
    private double heldDirection(boolean forward, boolean reverse) {
        if (forward == reverse) return 0.0;
        return forward ? 1.0 : -1.0;
    }

    private double clip(double value) {
        return Math.max(-1.0, Math.min(1.0, value)) + 0.0;   // + 0.0 turns -0.0 into 0.0 so idle never reads "-0.00"
    }

    private void showTelemetry(double requested1, double requested2) {
        telemetry.addLine("Hold controls to run; release to stop. No automatic movement. Test with the robot lifted.");
        telemetry.addData("Mode", mode);
        telemetry.addData("Intake 1 / hardware name", "%s / %s", RobotConfig.INTAKE_MOTOR_1,
                directionLabel(gamepad1.a, gamepad1.b));
        telemetry.addData("Intake 2 / hardware name", "%s / %s", RobotConfig.INTAKE_MOTOR_2,
                directionLabel(gamepad1.x, gamepad1.y));
        telemetry.addData("Intake forward = ", "%s %s / %s %s",
                RobotConfig.INTAKE_MOTOR_1, INTAKE_1_SIGN < 0 ? "negative" : "positive",
                RobotConfig.INTAKE_MOTOR_2, INTAKE_2_SIGN < 0 ? "negative" : "positive");
        telemetry.addData("Test power", "%.0f%% (D-pad up/down, max %.0f%%)",
                testPower * 100.0, MAX_POWER * 100.0);
        telemetry.addData("Requested power 1 / 2", "%.2f / %.2f", requested1, requested2);
        telemetry.addData("Motor readback 1 / 2", "%.2f / %.2f",
                intake1 == null ? 0.0 : intake1.getPower(),
                intake2 == null ? 0.0 : intake2.getPower());
        telemetry.addData("Encoder ticks 1 / 2", "%d / %d",
                intake1 == null ? 0 : intake1.getCurrentPosition(),
                intake2 == null ? 0 : intake2.getCurrentPosition());
        telemetry.addLine("Right/left trigger: pair forward/reverse at 100% (motor2B -100%, motor3B +100%)");
        telemetry.addLine("Right/left bumper: pair forward/reverse at the test power; both bumpers: stop");
        telemetry.addLine("A/B: intake 1 forward/reverse; X/Y: intake 2 forward/reverse");
        telemetry.update();
    }


    private String directionLabel(boolean forward, boolean reverse) {
        if (forward && reverse) return "conflicting buttons / stopped";
        if (forward) return "forward held";
        if (reverse) return "reverse held";
        return "stopped";
    }
}