package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.opmodes.auto.route.BioBuzzRoute.Alliance;

/** Red alliance. The route is defined once, in {@code route/BioBuzzRoute}. */
@Autonomous(name = "BioBuzz Auto: Red", group = "BioBuzz Auto")
public final class BioBuzzRedAuto extends BioBuzzAutoBase {
    @Override protected Alliance alliance() { return Alliance.RED; }
}
