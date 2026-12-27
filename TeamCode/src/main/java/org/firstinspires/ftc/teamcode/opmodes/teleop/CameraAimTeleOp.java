package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.MatchState;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.subsystems.TurretAim;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveWebcam;

import java.util.List;

/**
 * CAMERA AIM TELEOP: drive + turret AUTO AIM with the Logitech webcam ("camera") on the turret.
 * No launcher, intake, gates or flower arm: use it to get the aiming right on its own.
 *
 * HOW IT AIMS: the webcam finds the 4 AprilTags of the hive CELL you pick (your alliance only). Each
 * camera frame, together with the Pinpoint's position at the moment the frame was taken, gives the
 * cell's spot on the field. The hive doesn't move, so those spots are averaged into one steady spot.
 * Every loop the turret points from where the robot is NOW to that spot. Driving, strafing and turning
 * are followed at full loop speed from odometry, so the camera's noise and delay don't shake the aim,
 * and the turret stays on the cell even after it leaves view. The robot body never turns by itself.
 *
 *   INIT:  D-pad LEFT = RED, D-pad RIGHT = BLUE.  D-pad UP = SCOREBOARD cell, D-pad DOWN = AUDIENCE cell.
 *   PLAY:  left stick = drive / strafe, right stick X = turn
 *          D-pad UP / DOWN ...... switch to the SCOREBOARD / AUDIENCE cell (forgets the old spot)
 *          RIGHT BUMPER ......... auto aim ON / OFF (starts ON; OFF = turret holds still)
 *          D-pad LEFT / RIGHT ... aim OFF only: turn the turret by hand.  Y = aim OFF only: back to straight
 *          X .................... forget the cell's spot and find it again with the camera
 *
 * The controller rumbles when the aim locks on. Settings: config/TurretConfig and config/VisionConfig.
 * START WITH THE TURRET POINTING STRAIGHT AHEAD and the robot still (odometry zeroes at INIT).
 */
@TeleOp(name = "Camera Aim TeleOp", group = "Test")
public final class CameraAimTeleOp extends OpMode {
    /** The cell counts as "in view" (and "aimed" can be YES) only if it was seen this recently. */
    private static final double READY_MAX_AGE_S = 0.5;

    private boolean blue;
    private HiveWebcam.Cell cell = HiveWebcam.Cell.SCOREBOARD;
    private HiveWebcam camera;
    private Turret turret;
    private GoBildaPinpointDriver pinpoint;   // null = no odometry: the turret holds its last angle
    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private List<LynxModule> hubs;

    private boolean aimOn = true, lastBumper, wasAimed;
    // Robot pose this loop (Pinpoint frame: inches, x = forward at INIT, y = left; heading deg, left turn = +)
    private double x, y, heading;
    private final TurretAim aim = new TurretAim();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime runClock = new ElapsedTime();

    // =================================================== INIT ===================================================
    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        if (MatchState.fresh(10 * 60 * 1000)) blue = MatchState.blue;   // same alliance as the last auto

        frontLeft = motor(RobotConfig.FRONT_LEFT_MOTOR, DcMotorSimple.Direction.REVERSE);
        frontRight = motor(RobotConfig.FRONT_RIGHT_MOTOR, DcMotorSimple.Direction.FORWARD);
        backLeft = motor(RobotConfig.BACK_LEFT_MOTOR, DcMotorSimple.Direction.REVERSE);
        backRight = motor(RobotConfig.BACK_RIGHT_MOTOR, DcMotorSimple.Direction.FORWARD);

        turret = new Turret(hardwareMap);
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
        if (pinpoint != null) {
            // Same pod setup as Pedro (pedro/Constants), so x/y are the robot center's position.
            pinpoint.setOffsets(Constants.LOCALIZER_CONFIG.xPodOffset.get(), Constants.LOCALIZER_CONFIG.yPodOffset.get(),
                    Constants.LOCALIZER_CONFIG.offsetUnits.get());
            pinpoint.setEncoderResolution(Constants.LOCALIZER_CONFIG.podType.get());
            pinpoint.setEncoderDirections(Constants.LOCALIZER_CONFIG.xPodDirection.get(),
                    Constants.LOCALIZER_CONFIG.yPodDirection.get());
            pinpoint.resetPosAndIMU();         // the robot must be still
        }
        camera = new HiveWebcam(hardwareMap, !blue);
    }

    @Override
    public void init_loop() {
        boolean wantBlue = gamepad1.dpad_right || (blue && !gamepad1.dpad_left);
        if (wantBlue != blue) {                // alliance changed: restart the camera for the other tags
            blue = wantBlue;
            camera.close();
            camera = new HiveWebcam(hardwareMap, !blue);
        }
        chooseCell();
        readPose();
        camera.update(cell);                   // keeps "Tags seen" live
        telemetry.addData("Alliance", (blue ? "BLUE" : "RED") + "   (D-pad left = RED, right = BLUE)");
        telemetry.addData("Aiming at", cellText() + "   (D-pad up = scoreboard, down = audience)");
        telemetry.addData("Webcam", camera.status());
        telemetry.addData("Tags seen", camera.tagsSeen());
        telemetry.addData("Turret", turret.present() ? "found - point it STRAIGHT AHEAD"
                : "NOT FOUND (" + TurretConfig.RIGHT_SERVO + " / " + TurretConfig.LEFT_SERVO + ")");
        telemetry.addData("Odometry (Pinpoint)", pinpoint == null ? "NOT FOUND - aim can't follow the robot moving"
                : gyroStatus() + String.format(", heading %.1f deg (turn the robot left: goes UP)", heading));
        telemetry.addLine("Press PLAY when ready");
    }

    @Override
    public void start() {
        runClock.reset();
        loopTimer.reset();
        turret.resetClock();
    }

    // =================================================== LOOP ===================================================
    @Override
    public void loop() {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        for (LynxModule hub : hubs) hub.clearBulkCache();
        if (gamepad1.right_bumper && !lastBumper) aimOn = !aimOn;
        lastBumper = gamepad1.right_bumper;
        chooseCell();
        if (gamepad1.x) aim.forget();

        // ---- camera + odometry: update the cell's averaged spot on the field ----
        readPose();
        aim.update(runClock.milliseconds(), x, y, heading, turret.angle(), turret.target(), camera.update(cell));

        // ---- turret: point from where the robot is now (plus a little lead) to the spot ----
        if (aimOn) {
            if (aim.hasCell()) turret.setTarget(aim.turretTarget());
        } else {
            double dt = loopMs / 1000.0;
            double t = turret.target();
            if (gamepad1.dpad_right) t += TurretConfig.NUDGE_DEG_PER_SEC * dt;
            if (gamepad1.dpad_left) t -= TurretConfig.NUDGE_DEG_PER_SEC * dt;
            if (gamepad1.y) t = 0.0;
            turret.setTarget(t);
        }
        turret.update();

        // ---- drive (always the driver) ----
        drive(-gamepad1.left_stick_y, gamepad1.left_stick_x * 1.1, gamepad1.right_stick_x);

        // ---- telemetry ----
        boolean recent = aim.seenWithin(READY_MAX_AGE_S);
        boolean aimed = aimOn && turret.present() && aim.hasCell() && recent && turret.atTarget()
                && Math.abs(aim.cameraErrorDeg()) < TurretConfig.AIM_TOLERANCE_DEG;
        if (aimed && !wasAimed) gamepad1.rumble(150);
        wasAimed = aimed;

        telemetry.addData("AIMED", aimed ? "YES" : "no");
        telemetry.addData("Aiming at", (blue ? "BLUE " : "RED ") + cellText());
        telemetry.addData("Auto aim", !aimOn ? "OFF (D-pad left/right by hand, Y = straight)"
                : !aim.hasCell() ? "looking for the cell"
                : recent ? "LOCKED (cell in view)" : "HOLDING (cell out of view, following odometry)");
        if (!recent && camera.otherCellSeen()) {
            telemetry.addLine(">> I see your " + HiveWebcam.other(cell) + " cell, not the " + cell
                    + " one. D-pad up/down to switch.");
        }
        telemetry.addData("Cell distance", aim.hasCell() ? String.format("%.0f in", aim.distanceIn()) : "-");
        if (!camera.present()) telemetry.addLine("WEBCAM NOT FOUND: " + camera.status());
        if (!turret.present()) telemetry.addLine("TURRET NOT FOUND");
        if (pinpoint == null) telemetry.addLine("PINPOINT NOT FOUND: aim can't follow the robot moving");
        telemetry.addLine("--- debug ---");
        telemetry.addData("Loop", "%.0f ms", loopMs);
        telemetry.addData("Tags seen", camera.tagsSeen());
        telemetry.addData("Camera aim error (+ = turret should go right)", aim.cameraConfirmed()
                ? String.format("%.1f deg", aim.cameraErrorDeg()) : "-");
        telemetry.addData("Frames", aim.debugFrames());
        telemetry.addData("Cell spot", aim.debugSpot());
        telemetry.addData("Robot", "x %.1f, y %.1f in, heading %.1f deg", x, y, heading);
        telemetry.addData("Turret angle / target", "%.1f / %.1f deg", turret.angle(), turret.target());
        telemetry.addData("Servo pos right / left", turret.positions());
    }

    @Override
    public void stop() {
        drive(0, 0, 0);
        camera.close();
    }

    // =================================================== HELPERS ===================================================
    private void chooseCell() {
        HiveWebcam.Cell picked = gamepad1.dpad_up ? HiveWebcam.Cell.SCOREBOARD
                : gamepad1.dpad_down ? HiveWebcam.Cell.AUDIENCE : cell;
        if (picked != cell) {                  // forget the old cell, so the turret doesn't hold on it
            cell = picked;
            aim.forget();
        }
    }

    private String cellText() {
        int first = HiveWebcam.firstTagId(!blue, cell);
        return (cell == HiveWebcam.Cell.SCOREBOARD ? "SCOREBOARD" : "AUDIENCE") + " cell (tags " + first + "-" + (first + 3) + ")";
    }

    private void readPose() {
        if (pinpoint == null) return;          // pose stays 0: the turret just holds its angle
        pinpoint.update();
        x = pinpoint.getPosX(DistanceUnit.INCH);
        y = pinpoint.getPosY(DistanceUnit.INCH);
        heading = pinpoint.getHeading(AngleUnit.DEGREES);
    }

    /** READY, or what is wrong. Calibrating takes about a quarter second after INIT; keep the robot still. */
    private String gyroStatus() {
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        switch (status) {
            case READY: return "READY";
            case CALIBRATING: return "CALIBRATING (keep the robot still)";
            case NOT_READY: return "NOT READY (still starting up)";
            case FAULT_NO_PODS_DETECTED:
            case FAULT_X_POD_NOT_DETECTED:
            case FAULT_Y_POD_NOT_DETECTED: return status + " (check the odometry pod cables)";
            default: return status.toString();
        }
    }

    private DcMotor motor(String name, DcMotorSimple.Direction direction) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(direction);   // same as pedro/Constants
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }

    private void drive(double forward, double strafe, double turn) {
        double max = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1.0);
        frontLeft.setPower((forward + strafe + turn) / max);
        backLeft.setPower((forward - strafe + turn) / max);
        frontRight.setPower((forward - strafe - turn) / max);
        backRight.setPower((forward + strafe - turn) / max);
    }
}
