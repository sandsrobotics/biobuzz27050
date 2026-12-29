package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Back to the AUDIENCE wall: waits for our partner to tip the HIVE, see MatchAuto. Same route as AutoRedFar. */
@Autonomous(name = "AutoBlueAud", group = "1 Match")
public final class AutoBlueAud extends MatchAuto {
    public AutoBlueAud() { super(true, true); }
}
