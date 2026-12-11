package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.auto.route.BioBuzzRoute.Alliance;

/** Blue alliance: the red route rotated 180 degrees about the field center. */
@Autonomous(name = "BioBuzz Auto: Blue", group = "BioBuzz Auto")
public final class BioBuzzBlueAuto extends BioBuzzAutoBase {
    @Override protected Alliance alliance() { return Alliance.BLUE; }
}
