package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "AUTO Blue", group = "1 Match")
public final class AutoBlue extends MatchAuto {
    @Override protected boolean blue() { return true; }
}
