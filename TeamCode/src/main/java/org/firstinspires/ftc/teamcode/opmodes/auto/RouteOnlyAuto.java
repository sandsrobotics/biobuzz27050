package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute.Move;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/** Drive-only route validation using the same manual drivetrain interface as TeleOp. */
public abstract class RouteOnlyAuto extends OpMode {
    protected abstract boolean blue();

    private enum Stage { WAITING, ROUTE, DONE }
    private final ElapsedTime telemetryClock = new ElapsedTime();
    private final List<Move> moves = new ArrayList<>();
    private Follower follower;
    private ManualPathDrive drive;
    private Stage stage = Stage.WAITING;
    private int moveIndex;
    private boolean turningToGarden;

    @Override
    public void init() {
        follower = Constants.createWithCaps(hardwareMap, AutoConfig.MAX_VELOCITY,
                AutoConfig.MAX_ACCELERATION, AutoConfig.MAX_DECELERATION);
        drive = new ManualPathDrive(follower, blue());
        follower.setPose(MovePaths.pose(blue(), FieldConfig.START));
        moves.add(MatchRoute.CLEAR_WALL);
        moves.add(MatchRoute.TO_GARDEN);
        moves.add(MatchRoute.INTO_GARDEN);
        moves.add(MatchRoute.GARDEN_TO_FAR);
        moves.add(MatchRoute.INTO_FLOWER);
        moves.add(MatchRoute.FLOWER_TO_FAR);
        moves.add(MatchRoute.park(FieldConfig.FAR_RETURN));
    }

    @Override
    public void init_loop() {
        follower.update();
        showTelemetry();
    }

    @Override
    public void start() {
        follower.setPose(MovePaths.pose(blue(), FieldConfig.START));
        follower.update();
        moveIndex = 0;
        turningToGarden = false;
        drive.begin(moves.get(moveIndex));
        stage = Stage.ROUTE;
    }

    @Override
    public void loop() {
        follower.update();
        if (stage == Stage.ROUTE) {
            if (turningToGarden) {
                if (drive.turnTo(FieldConfig.START_GARDEN_HEADING)) {
                    turningToGarden = false;
                    moveIndex++;
                    beginNextMove();
                }
            } else if (drive.updateMove()) {
                moveIndex++;
                if (moveIndex == 1) {
                    turningToGarden = true;
                } else {
                    beginNextMove();
                }
            }
        }
        showTelemetry();
    }

    private void beginNextMove() {
        if (moveIndex >= moves.size()) {
            drive.stop();
            stage = Stage.DONE;
        } else {
            drive.begin(moves.get(moveIndex));
        }
    }

    private void showTelemetry() {
        if (telemetryClock.seconds() < 0.2) return;
        telemetryClock.reset();
        Pose p = follower.pose();
        telemetry.addData("Route only", stage);
        telemetry.addData("Target", drive.targetLabel());
        telemetry.addData("Manual F/S/T", "%.2f / %.2f / %.2f",
                drive.forwardCommand(), drive.strafeCommand(), drive.turnCommand());
        Map<String, Object> wheels = follower.drivetrain.debug();
        telemetry.addData("Wheel FL/FR", "%s / %s", wheels.get("leftFrontWheelPower"), wheels.get("rightFrontWheelPower"));
        telemetry.addData("Wheel BL/BR", "%s / %s", wheels.get("leftBackWheelPower"), wheels.get("rightBackWheelPower"));
        telemetry.addData("Pose", "%.1f, %.1f, %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        if (drive != null) drive.stop();
        if (follower != null) follower.stop();
    }
}
