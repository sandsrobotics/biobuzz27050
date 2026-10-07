package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

/** Low-power, one-motor-at-a-time test to identify the intake roller. */
@TeleOp(name = "Motor Finder Test", group = "BioBuzz Test")
public class IntakeTestTeleOp extends OpMode {
    private static final String[] MOTOR_NAMES = {"motor0B", "motor1B", "motor2B", "motor3B"};
    private static final double POWER_STEP = 0.05;
    private static final double MAX_TEST_POWER = 1.0;

    private final DcMotor[] motors = new DcMotor[MOTOR_NAMES.length];
    private int selectedMotor = 0;
    private double testPower = 0.25;
    private boolean previousPowerUp;
    private boolean previousPowerDown;

    @Override
    public void init() {
        for (int i = 0; i < MOTOR_NAMES.length; i++) {
            motors[i] = hardwareMap.get(DcMotor.class, MOTOR_NAMES[i]);
            motors[i].setPower(0);
        }
        showInstructions();
    }

    @Override
    public void loop() {
        // D-pad selects one motor. Bumpers spin it forward/reverse only while held.
        if (gamepad1.dpad_up) selectedMotor = 0;
        if (gamepad1.dpad_right) selectedMotor = 1;
        if (gamepad1.dpad_down) selectedMotor = 2;
        if (gamepad1.dpad_left) selectedMotor = 3;

        // Gamepad 2 D-pad adjusts power one step per press, from 0.0 to 1.0.
        if (gamepad2.dpad_up && !previousPowerUp) {
            testPower = Math.min(MAX_TEST_POWER, testPower + POWER_STEP);
        }
        if (gamepad2.dpad_down && !previousPowerDown) {
            testPower = Math.max(0.0, testPower - POWER_STEP);
        }
        previousPowerUp = gamepad2.dpad_up;
        previousPowerDown = gamepad2.dpad_down;

        double power = gamepad1.right_bumper ? testPower
                : gamepad1.left_bumper ? -testPower : 0.0;
        for (int i = 0; i < motors.length; i++) {
            motors[i].setPower(i == selectedMotor ? power : 0.0);
        }

        telemetry.addData("Selected motor", "%s (D-pad %s)", MOTOR_NAMES[selectedMotor],
                selectedMotor == 0 ? "UP" : selectedMotor == 1 ? "RIGHT"
                        : selectedMotor == 2 ? "DOWN" : "LEFT");
        telemetry.addData("Set power", "%.0f%%", testPower * 100.0);
        telemetry.addData("Motor output", "%.0f%%", power * 100.0);
        telemetry.addLine("Gamepad 2 D-pad up/down adjusts power by 5%");
        telemetry.addLine("Gamepad 1: right bumper forward; left bumper reverse");
        telemetry.addLine("Release bumper to stop. Only selected motor runs.");
        telemetry.update();
    }

    @Override
    public void stop() {
        for (DcMotor motor : motors) {
            if (motor != null) motor.setPower(0);
        }
    }

    private void showInstructions() {
        telemetry.addLine("Motor finder ready; test with robot safely lifted.");
        telemetry.addLine("D-pad selects motor0B/1B/2B/3B (up/right/down/left)");
        telemetry.addLine("Gamepad 2 D-pad up/down adjusts power by 5%.");
        telemetry.addLine("Gamepad 1 right/left bumper spins forward/reverse.");
        telemetry.update();
    }
}
