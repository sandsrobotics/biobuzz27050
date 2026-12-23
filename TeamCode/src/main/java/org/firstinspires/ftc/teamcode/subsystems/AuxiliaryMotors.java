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
    private final DcMotorEx transfer1;
    private final DcMotorEx transfer2;
    // Last values sent to the hubs. Every hardware write is a blocking transaction with the
    // (expansion) hub, so unchanged commands are skipped. NaN forces the first write.
    private double lastLauncherRpm = Double.NaN;
    private double lastIntakePower = Double.NaN;
    private double lastTransferRpm = Double.NaN;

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
        transfer1 = hardwareMap.get(DcMotorEx.class, RobotConfig.INTAKE_MOTOR_1);
        transfer2 = hardwareMap.get(DcMotorEx.class, RobotConfig.INTAKE_MOTOR_2);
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
        setMechanism(launcherRpm, intakePower, 0.0);
    }

    /** During a shot the feeder pair runs at a steady signed RPM; collection remains power based. */
    public void setMechanism(double launcherRpm, double intakePower, double transferRpm) {
        if (launcherRpm != lastLauncherRpm) {
            double launcher = launcherRpm * RobotConfig.LAUNCHER_DIRECTION_SIGN;
            LauncherSpeed.setRpm(launcher1, launcher);
            LauncherSpeed.setRpm(launcher2, launcher);
            lastLauncherRpm = launcherRpm;
        }
        if (transferRpm != lastTransferRpm) {
            if (transferRpm == 0.0) {
                if (Double.isFinite(lastTransferRpm) && lastTransferRpm != 0.0) {
                    transfer1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    transfer2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }
                transfer1.setPower(0.0);
                transfer2.setPower(0.0);
            } else {
                transfer1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                transfer2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                LauncherSpeed.setRpm(transfer1, -transferRpm);
                LauncherSpeed.setRpm(transfer2, transferRpm);
            }
            lastTransferRpm = transferRpm;
        }
        if (transferRpm != 0.0) {
            lastIntakePower = Double.NaN;
        } else if (intakePower != lastIntakePower) {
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

    /** Launcher and feeder encoder speeds followed by feeder motor power readbacks. */
    public String speedSummary() {
        return String.format("launcher %.0f / %.0f RPM; transfer %.0f / %.0f RPM",
                launcherRpm1(), launcherRpm2(), LauncherSpeed.getRpm(transfer1),
                LauncherSpeed.getRpm(transfer2));
    }
}
