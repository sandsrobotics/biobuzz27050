package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.RobotConfig;

/** Low-power, one-motor-at-a-time test to identify the intake roller. */
@TeleOp(name = "Motor Finder Test", group = "BioBuzz Test")
public class IntakeTestTeleOp extends OpMode {
    private final String[] motorNames = RobotConfig.auxiliaryMotorNames();
    private final DcMotor[] motors = new DcMotor[motorNames.length];
    private int selectedMotor = 0;
    private double testPower = RobotConfig.MOTOR_FINDER_DEFAULT_POWER;
    private boolean previousPowerUp;
    private boolean previousPowerDown;
    private static final double INTAKE_1_SIGN = -1.0;  // motor2B runs negative
    private static final double INTAKE_2_SIGN = +1.0;  // motor3B runs positive

    @Override
    public void init() {
        for (int i = 0; i < motorNames.length; i++) {
            motors[i] = hardwareMap.get(DcMotor.class, motorNames[i]);
            motors[i].setPower(0);
        }
        showInstructions();
    }

    @Override
    public void loop() {
        // Gamepad 1 face buttons select a motor; its bumpers run it while held.
        if (gamepad1.a) selectedMotor = 0;
        if (gamepad1.b) selectedMotor = 1;
        if (gamepad1.x) selectedMotor = 2;
        if (gamepad1.y) selectedMotor = 3;

        // Gamepad 1 D-pad adjusts power one step per press.
        if (gamepad1.dpad_up && !previousPowerUp) {
            testPower = Math.min(RobotConfig.MOTOR_FINDER_MAX_POWER,
                    testPower + RobotConfig.MOTOR_FINDER_POWER_STEP);
        }
        if (gamepad1.dpad_down && !previousPowerDown) {
            testPower = Math.max(0.0, testPower - RobotConfig.MOTOR_FINDER_POWER_STEP);
        }
        previousPowerUp = gamepad1.dpad_up;
        previousPowerDown = gamepad1.dpad_down;

        double power = gamepad1.right_bumper ? testPower
                : gamepad1.left_bumper ? -testPower : 0.0;
        for (int i = 0; i < motors.length; i++) {
            motors[i].setPower(i == selectedMotor ? power : 0.0);
        }

        telemetry.addData("Selected motor", "%s (Gamepad 1 %s)", motorNames[selectedMotor],
                selectedMotor == 0 ? "A" : selectedMotor == 1 ? "B"
                        : selectedMotor == 2 ? "X" : "Y");
        telemetry.addData("Set power", "%.0f%%", testPower * 100.0);
        telemetry.addData("Motor output", "%.0f%%", power * 100.0);
        telemetry.addLine("Gamepad 1 A/B/X/Y selects a motor; bumpers run it");
        telemetry.addLine("Gamepad 1 D-pad up/down adjusts power by 5%");
        telemetry.addLine("Right bumper forward; left bumper reverse");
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
        telemetry.addData("Gamepad 1 A/B/X/Y selects", "%s / %s / %s / %s",
                motorNames[0], motorNames[1], motorNames[2], motorNames[3]);
        telemetry.addLine("Gamepad 1 D-pad up/down adjusts power by 5%.");
        telemetry.addLine("Gamepad 1 right/left bumper spins forward/reverse.");
        telemetry.update();
    }
}
