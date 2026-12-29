package org.firstinspires.ftc.teamcode.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.ShotConfig;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

import java.util.List;

/**
 * FLYWHEEL PIDF TUNER. Change the launcher PIDF live, watch the speed graph in Panels, and measure
 * how far each ball pulls the flywheels down and how long they take to come back.
 * When it shoots well, copy the four numbers it shows into config/ShotConfig (LAUNCHER_P/I/D/F).
 *
 *   A .............. flywheels on / off (at TARGET_RPM)
 *   D-pad up/down .. target RPM +/- 50
 *   X .............. MEASURE F: spins open-loop at F_TEST_POWER for 2.5 s and works F out from the speed
 *   D-pad left/right choose P / I / D / F;   right bumper = raise it, left bumper = lower it
 *   B (hold) ....... SHOOT: gate open + transfer feeding while held (load balls first)
 *
 * The values are also editable in Panels > Configurables (FlywheelPIDFTuner).
 * Graph (Panels): Target, RPM 1, RPM 2.
 */
@Configurable
@TeleOp(name = "Flywheel PIDF Tuner", group = "9 Tests")
public final class FlywheelPIDFTuner extends OpMode {
    public static double P = ShotConfig.LAUNCHER_P;
    public static double I = ShotConfig.LAUNCHER_I;
    public static double D = ShotConfig.LAUNCHER_D;
    public static double F = ShotConfig.LAUNCHER_F;
    public static double TARGET_RPM = 1675.0;
    /** Open-loop power used to measure F. ~0.6-0.8: near the shooting speed, below full power. */
    public static double F_TEST_POWER = 0.7;
    /** "Recovered" = both flywheels back within this many RPM of the target. */
    public static double RECOVERED_RPM = 30.0;

    private static final String[] GAIN_NAMES = {"P", "I", "D", "F"};
    private static final double[] GAIN_STEPS = {5.0, 0.5, 1.0, 0.2};
    private static final double F_SPINUP_S = 1.5, F_MEASURE_S = 1.0;

    private DcMotorEx motor1, motor2;
    private Intake intake;
    private Gate gate;
    private VoltageSensor battery;
    private List<LynxModule> hubs;
    private TelemetryManager panels;

    private boolean spinning, measuringF;
    private int gain = 3;   // start on F: tune it first
    private double appliedP = Double.NaN, appliedI, appliedD, appliedF;
    private double appliedTarget = Double.NaN;
    private boolean pA, pX, pUp, pDown, pLeft, pRight, pLB, pRB;

    // measuring F
    private final ElapsedTime fClock = new ElapsedTime();
    private double fTicksSum, fVoltSum;
    private int fSamples;
    private String fResult = "not measured (press X)";

    // shot recovery
    private final ElapsedTime dipClock = new ElapsedTime();
    private boolean inDip;
    private double dipMin;
    private String lastDip = "-";

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        motor1 = setUp(RobotConfig.LAUNCHER_MOTOR_1, RobotConfig.LAUNCHER_1_REVERSED);
        motor2 = setUp(RobotConfig.LAUNCHER_MOTOR_2, RobotConfig.LAUNCHER_2_REVERSED);
        intake = new Intake(hardwareMap);
        gate = new Gate(hardwareMap);
        battery = hardwareMap.voltageSensor.iterator().next();
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        telemetry.setMsTransmissionInterval(100);
    }

    private DcMotorEx setUp(String name, boolean reversed) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // coast down, don't brake the flywheel
        m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        m.setPower(0.0);
        return m;
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double rpm1 = motor1.getVelocity() * 60.0 / RobotConfig.LAUNCHER_TICKS_PER_REV;
        double rpm2 = motor2.getVelocity() * 60.0 / RobotConfig.LAUNCHER_TICKS_PER_REV;
        double volts = battery.getVoltage();

        buttons();
        if (measuringF) measureF(volts);
        else runClosedLoop();

        boolean shooting = gamepad1.b && spinning && !measuringF;
        gate.setOpen(shooting, time * 1000.0);
        intake.set(shooting ? 1.0 : 0.0, shooting ? ShotConfig.TRANSFER_RPM : 0.0);
        trackDip(Math.min(rpm1, rpm2));

        double target = spinning && !measuringF ? TARGET_RPM : 0.0;
        panels.addData("Target", target);
        panels.addData("RPM 1", rpm1);
        panels.addData("RPM 2", rpm2);
        panels.update();

        telemetry.addLine("A = spin, B (hold) = shoot, X = measure F, D-pad L/R pick gain, bumpers change it");
        telemetry.addData("State", measuringF ? "MEASURING F..." : spinning ? "SPINNING" : "stopped");
        telemetry.addData("Target / RPM", "%.0f / %.0f, %.0f  (error %.0f, %.0f)",
                TARGET_RPM, rpm1, rpm2, rpm1 - TARGET_RPM, rpm2 - TARGET_RPM);
        telemetry.addData("Battery", "%.2f V", volts);
        for (int i = 0; i < 4; i++) {
            telemetry.addData((i == gain ? ">> " : "   ") + GAIN_NAMES[i], "%.3f  (step %.1f)", gainValue(i), GAIN_STEPS[i]);
        }
        telemetry.addData("Measured F", fResult);
        telemetry.addData("Last shot dip", lastDip);
        telemetry.addLine(String.format("Copy to ShotConfig: P=%.2f I=%.2f D=%.2f F=%.3f", P, I, D, F));
    }

    private void buttons() {
        if (gamepad1.a && !pA && !measuringF) spinning = !spinning;
        if (gamepad1.dpad_up && !pUp) TARGET_RPM += 50;
        if (gamepad1.dpad_down && !pDown) TARGET_RPM = Math.max(0, TARGET_RPM - 50);
        if (gamepad1.dpad_left && !pLeft) gain = (gain + 3) % 4;
        if (gamepad1.dpad_right && !pRight) gain = (gain + 1) % 4;
        if (gamepad1.right_bumper && !pRB) setGain(gain, gainValue(gain) + GAIN_STEPS[gain]);
        if (gamepad1.left_bumper && !pLB) setGain(gain, Math.max(0.0, gainValue(gain) - GAIN_STEPS[gain]));
        if (gamepad1.x && !pX && !measuringF) startMeasureF();
        pA = gamepad1.a; pX = gamepad1.x; pUp = gamepad1.dpad_up; pDown = gamepad1.dpad_down;
        pLeft = gamepad1.dpad_left; pRight = gamepad1.dpad_right; pLB = gamepad1.left_bumper; pRB = gamepad1.right_bumper;
    }

    private double gainValue(int i) { return i == 0 ? P : i == 1 ? I : i == 2 ? D : F; }

    private void setGain(int i, double v) {
        if (i == 0) P = v; else if (i == 1) I = v; else if (i == 2) D = v; else F = v;
    }

    /** Closed-loop velocity control; re-sends the PIDF / target only when they change (also from Panels). */
    private void runClosedLoop() {
        if (P != appliedP || I != appliedI || D != appliedD || F != appliedF) {
            PIDFCoefficients c = new PIDFCoefficients(P, I, D, F);
            motor1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
            motor2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, c);
            appliedP = P; appliedI = I; appliedD = D; appliedF = F;
            appliedTarget = Double.NaN;   // re-send the target so the new gains take effect
        }
        double target = spinning ? TARGET_RPM : 0.0;
        if (target == appliedTarget) return;
        appliedTarget = target;
        if (target == 0.0) {
            motor1.setPower(0.0);
            motor2.setPower(0.0);
        } else {
            double tps = target * RobotConfig.LAUNCHER_TICKS_PER_REV / 60.0;
            motor1.setVelocity(tps);
            motor2.setVelocity(tps);
        }
    }

    private void startMeasureF() {
        measuringF = true;
        spinning = false;
        fTicksSum = 0; fVoltSum = 0; fSamples = 0;
        motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // open loop: power in, speed out
        motor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor1.setPower(F_TEST_POWER);
        motor2.setPower(F_TEST_POWER);
        fClock.reset();
    }

    /**
     * The hub's velocity loop outputs F * target / 32767 as power. So at steady speed v (ticks/s) from
     * power p, the F that gives that speed with no error is 32767 * p / v.
     */
    private void measureF(double volts) {
        double t = fClock.seconds();
        if (t > F_SPINUP_S) {
            fTicksSum += (Math.abs(motor1.getVelocity()) + Math.abs(motor2.getVelocity())) / 2.0;
            fVoltSum += volts;
            fSamples++;
        }
        if (t < F_SPINUP_S + F_MEASURE_S) return;
        motor1.setPower(0.0);
        motor2.setPower(0.0);
        motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        measuringF = false;
        appliedTarget = Double.NaN;
        appliedP = Double.NaN;   // re-apply the PIDF after the mode change
        double tps = fTicksSum / Math.max(1, fSamples);
        if (tps < 1) { fResult = "FAILED: flywheels did not turn"; return; }
        F = 32767.0 * F_TEST_POWER / tps;
        fResult = String.format("%.3f (at %.0f RPM, %.2f V) - now set as F",
                F, tps * 60.0 / RobotConfig.LAUNCHER_TICKS_PER_REV, fVoltSum / Math.max(1, fSamples));
    }

    /** A shot: speed falls more than RECOVERED_RPM under the target; it ends when both are back within it. */
    private void trackDip(double slowest) {
        if (!spinning || measuringF) { inDip = false; return; }
        boolean low = slowest < TARGET_RPM - RECOVERED_RPM;
        if (low && !inDip) { inDip = true; dipMin = slowest; dipClock.reset(); }
        if (!inDip) return;
        dipMin = Math.min(dipMin, slowest);
        if (!low) {
            inDip = false;
            lastDip = String.format("dropped %.0f RPM, recovered in %.2f s", TARGET_RPM - dipMin, dipClock.seconds());
        }
    }

    @Override
    public void stop() {
        motor1.setPower(0.0);
        motor2.setPower(0.0);
        intake.stop();
        gate.setOpen(false, time * 1000.0);
    }
}
