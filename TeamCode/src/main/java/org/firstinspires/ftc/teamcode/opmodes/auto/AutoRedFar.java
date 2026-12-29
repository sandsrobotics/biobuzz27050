package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Back to the FAR (scoring table) wall: waits for our partner to tip the HIVE, see MatchAuto. Same route as AutoBlueAud. */
@Autonomous(name = "AutoRedFar", group = "1 Match")
public final class AutoRedFar extends MatchAuto {
    public AutoRedFar() { super(false, true); }
}
