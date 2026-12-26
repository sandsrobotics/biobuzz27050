package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "AUTO Red", group = "1 Match")
public final class AutoRed extends MatchAuto {
    @Override protected boolean blue() { return false; }
}
