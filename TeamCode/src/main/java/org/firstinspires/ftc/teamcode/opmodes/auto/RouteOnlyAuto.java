package org.firstinspires.ftc.teamcode.opmodes.auto;

/** Drive-only route check from the GARDEN start: the match auto with no shooting, no intake and no flower arm. */
public abstract class RouteOnlyAuto extends MatchAuto {
    protected RouteOnlyAuto(boolean blue) {
        super(blue, false);
        driveOnly = true;
    }
}
