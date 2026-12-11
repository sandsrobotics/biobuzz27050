package org.firstinspires.ftc.teamcode.subsystems;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConfig;

/** Manual controls for the four non-drivetrain motors named in the motor finder OpMode. */
public final class AuxiliaryMotors {
    private final String[] motorNames = RobotConfig.auxiliaryMotorNames();
    private final DcMotor[] motors = new DcMotor[motorNames.length];
    private final DcMotorEx launcher1;
    private final DcMotorEx launcher2;
    // Last values sent to the hubs. Every hardware write is a blocking transaction with the
    // (expansion) hub, so unchanged commands are skipped. NaN forces the first write.
    private double lastLauncherRpm = Double.NaN;
    private double lastIntakePower = Double.NaN;

    public AuxiliaryMotors(HardwareMap hardwareMap) {
        for (int i = 0; i < motorNames.length; i++) {
            motors[i] = hardwareMap.get(DcMotor.class, motorNames[i]);
            // Intake direction is represented by signed commands below, matching Intake Pair Test.
            if (i == 2 || i == 3) motors[i].setDirection(DcMotorSimple.Direction.FORWARD);

            motors[i].setPower(0.0);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        launcher1 = hardwareMap.get(DcMotorEx.class, RobotConfig.LAUNCHER_MOTOR_1);
        launcher2 = hardwareMap.get(DcMotorEx.class, RobotConfig.LAUNCHER_MOTOR_2);
        LauncherSpeed.configure(launcher1);
        LauncherSpeed.configure(launcher2);
    }

    private void setIntakePower(double intakePower) {
        double clipped = Math.max(-RobotConfig.AUXILIARY_MAX_POWER,
                Math.min(RobotConfig.AUXILIARY_MAX_POWER, intakePower));
        motors[2].setPower(-clipped);
        motors[3].setPower(clipped);
    }

    /** Positive launcher RPM = configured direction; intake uses motor2B negative, motor3B positive. */
    public void setMechanism(double launcherRpm, double intakePower) {
        if (launcherRpm != lastLauncherRpm) {
            double launcher = launcherRpm * RobotConfig.LAUNCHER_DIRECTION_SIGN;
            LauncherSpeed.setRpm(launcher1, launcher);
            LauncherSpeed.setRpm(launcher2, launcher);
            lastLauncherRpm = launcherRpm;
        }
        if (intakePower != lastIntakePower) {
            setIntakePower(intakePower);
            lastIntakePower = intakePower;
        }
    }

    public void stop() {
        setMechanism(0.0, 0.0);
    }

    /** Measured launcher speeds in RPM (each call is a hub read; do not call every loop pass). */
    public double launcherRpm1() { return LauncherSpeed.getRpm(launcher1); }

    public double launcherRpm2() { return LauncherSpeed.getRpm(launcher2); }

    /** Launcher encoder speeds followed by intake motor power readbacks. */
    public String speedSummary() {
        return String.format("%.0f / %.0f RPM; intake %.2f / %.2f", launcherRpm1(),
                launcherRpm2(), motors[2].getPower(), motors[3].getPower());
    }
}
