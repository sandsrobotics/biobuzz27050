package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "AUTO Route Only Blue", group = "Route Test")
public final class AutoRouteOnlyBlue extends RouteOnlyAuto {
    @Override
    protected boolean blue() { return true; }
}
