package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/** Registers the Pedro AutoTune procedures served by the Robot Controller. */
public final class Tuning {
    private Tuning() { }

    @Tuner
    public static Procedure mecanum() {
        return new MecanumTuner();
    }

    @Tuner
    public static Procedure pinpoint() {
        return new PinpointTuner();
    }

    @Tuner
    public static Procedure tests() {
        return new Tests(
                hardwareMap -> new Mecanum(hardwareMap, Constants.DRIVETRAIN_CONFIG),
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.LOCALIZER_CONFIG),
                () -> new Foresight(Constants.FORESIGHT_CONFIG)
        );
    }

    @Tuner
    public static Procedure foresight() {
        return new ForesightTuner(
                hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.LOCALIZER_CONFIG),
                hardwareMap -> new Mecanum(hardwareMap, Constants.DRIVETRAIN_CONFIG)
        );
    }
}
