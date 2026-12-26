package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "AUTO Route Only Red", group = "Route Test")
public final class AutoRouteOnlyRed extends RouteOnlyAuto {
    @Override
    protected boolean blue() { return false; }
}
