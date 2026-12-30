package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * THE BUTTON MAP. ONE controller. To change a button, edit ONE line below. What a button starts is in MatchTeleOp / VKTelOp.
 *
 *   LEFT STICK ........ drive: up/down = forward/back, left/right = slide sideways (strafe)
 *   RIGHT STICK X ..... turn
 *
 *   RIGHT TRIGGER ..... SHOOT: tap ONCE, all balls go as soon as the flywheels are ready, at the latest
 *                       ShotConfig.SHOT_WAIT_SECONDS after the tap. STAND STILL. Tap again to cancel.
 *                       The turret aims by itself but never holds a shot back: check where it points.
 *   RIGHT BUMPER ...... intake on / off. It stops by itself at 4 balls (lights GREEN) and starts again after the shot;
 *                       tap while it is stopped = run it anyway
 *   B ................. flower arm down / up
 *   Y ................. tell the robot the OTHER hive cell is up (the camera normally notices by itself)
 *
 *   HOLD to drive somewhere, LET GO to stop and drive by hand (the sticks do nothing while you hold):
 *     LEFT BUMPER ..... straight in front of the cell that is UP, facing it
 *     LEFT TRIGGER .... park
 *   BLOCKED + long rumble = something is in the way: let go, drive around it, hold again.
 *
 *   BACK .............. HOLD 1 s: reset the pose to the start spot (odometry drifted)
 *   In INIT: D-pad left / right = RED / BLUE, D-pad down / up = start on the AUDIENCE / SCORING side.
 *
 *   ONLY TELEOP:   X ..... HOLD: gates open by hand (the intake stops meanwhile)
 *   ONLY VKTelOp:  A ..... HOLD: drive beside the hive, in line with the cell that is UP
 *                  X ..... turret auto aim on / off. Turning it back ON finds the cell again: if the aim drifts, tap X twice.
 *                  LEFT TRIGGER + RIGHT STICK X, auto aim OFF: turn the turret by hand (no parking then)
 *                  The intake starts ON.
 *
 * Nothing depends on how hard you press: the triggers count as pressed past halfway. Only the sticks are analog.
 * Every "...pressed" method remembers the last state, so call each one exactly once per loop.
 */
public final class Controls {
    private static final double STICK_DEADBAND = 0.05;
    private static final double TRIGGER_PRESSED = 0.5;   // a trigger counts as a button pressed past halfway

    private final Gamepad pad;
    private final Edge y = new Edge(),
            shot = new Edge(), flower = new Edge(), intake = new Edge(),
            turretAim = new Edge();

    public Controls(Gamepad pad) { this.pad = pad; }

    // ---- driving (sticks) ---------------------------------------------------------------------
    public double forward() { return deadband(-pad.left_stick_y); }     // stick up = forward
    public double strafe() { return deadband(-pad.left_stick_x); }      // stick right = slide right
    public double turn() { return deadband(-pad.right_stick_x); }       // stick right = turn right

    // ---- held buttons -------------------------------------------------------------------------
    public boolean holdGateOpen() { return pad.x; }                                // TELEOP only: VKTelOp uses X for the turret

    // ---- pressed once -------------------------------------------------------------------------
    public boolean shootBurst() { return shot.pressed(pad.right_trigger > TRIGGER_PRESSED); }   // tap: starts (or cancels) a burst
    public boolean otherHiveUp() { return y.pressed(pad.y); }
    public boolean flowerArmToggle() { return flower.pressed(pad.b); }
    public boolean intakeToggle() { return intake.pressed(pad.right_bumper); }
    public boolean turretAimToggle() { return turretAim.pressed(pad.x); }

    // ---- hold to drive somewhere -------------------------------------------------
    public boolean holdShootingSpot() { return pad.a; }                                 // VKTelOp only
    public boolean holdFrontSpot() { return pad.left_bumper; }
    public boolean holdPark() { return pad.left_trigger > TRIGGER_PRESSED; }         // VKTelOp: auto aim ON only, see turretByHand

    // ---- VKTelOp held -------------------------------------------------------------------------
    public boolean backHeld() { return pad.back; }                                   // the hold is timed by the OpMode
    public boolean turretByHand() { return pad.left_trigger > TRIGGER_PRESSED; }     // left trigger: right stick turns the turret
    public double turretStick() { return deadband(pad.right_stick_x); }             // stick right = turret right

    // ---- INIT only ----------------------------------------------------------------------------
    public boolean chooseRed() { return pad.dpad_left; }
    public boolean chooseBlue() { return pad.dpad_right; }
    public boolean chooseAudienceStart() { return pad.dpad_down; }   // VKTelOp: robot starts at the audience wall
    public boolean chooseScoringStart() { return pad.dpad_up; }      // VKTelOp: robot starts at the scoring (rear) wall

    // ---- helpers ------------------------------------------------------------------------------
    public void rumble(int ms) { pad.rumble(ms); }

    private static double deadband(double v) { return Math.abs(v) < STICK_DEADBAND ? 0.0 : v; }

    /** Remembers the previous state of one button so a press counts once. */
    private static final class Edge {
        private boolean previous;
        boolean pressed(boolean now) { boolean r = now && !previous; previous = now; return r; }
    }
}
