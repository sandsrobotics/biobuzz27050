package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * THE BUTTON MAP. ONE controller. Drive with the sticks. To change a button, edit ONE line below.
 *
 *   LEFT STICK ........ drive: up/down = forward/back, left/right = slide sideways (strafe)
 *   RIGHT STICK X ..... turn
 *
 *   RIGHT TRIGGER ..... SHOOT: tap ONCE for a burst. When the flywheels are at speed and the turret is on the hive, the
 *                       gates open and the intake feeds for ShotConfig.BURST_SECONDS. Tap again to cancel.
 *   RIGHT BUMPER ...... intake on / off (tap to toggle)
 *   B ................. flower arm down / up (toggle)
 *   Y ................. tell the robot the OTHER hive is up (the camera normally notices by itself)
 *
 *   HOLD to drive somewhere, LET GO to stop and drive by hand (the sticks do nothing while you hold):
 *     LEFT BUMPER ..... straight in front of the hive that is UP, facing it
 *     LEFT TRIGGER .... park
 *   BLOCKED + long rumble = something is in the way: let go, drive around it, hold again.
 *
 *   X ................. HOLD: gates OPEN by hand (they close when you let go)
 *   D-PAD UP .......... flywheel pre-spin on / off
 *   BACK .............. reset pose to the start by our GARDEN
 *   In INIT: D-pad left = RED, D-pad right = BLUE.
 *
 *   VKTelOp DIFFERENCES (everything above stays the same unless listed here):
 *   A ................. HOLD: drive beside the hive that is UP (turns only if the turret can't reach it)
 *   RIGHT TRIGGER ..... flywheels always spinning; tap = open blocker, wait, feed every ball, close. Doesn't wait for the aim.
 *   X ................. turret auto aim on / off (starts ON). Turning it back ON re-finds the hive:
 *                       if the aim drifts, tap X twice.
 *   LEFT TRIGGER ...... park only while turret auto aim is ON.
 *                       Auto aim OFF: hold it and RIGHT STICK X turns the turret by hand (the robot does not turn)
 *   BACK .............. HOLD 1 s = reset pose to the start spot (odometry drifted)
 *   D-PAD UP .......... not used
 *   In INIT: D-pad up = start on the SCORING side, D-pad down = start on the AUDIENCE side.
 *
 * Nothing depends on how hard you press: the triggers count as pressed past halfway. Only the sticks are analog.
 * Every "...pressed" method remembers the last state, so call each one exactly once per loop.
 */
public final class Controls {
    private static final double STICK_DEADBAND = 0.05;
    private static final double TRIGGER_PRESSED = 0.5;   // a trigger counts as a button pressed past halfway

    private final Gamepad pad;
    private final Edge y = new Edge(), up = new Edge(),
            back = new Edge(), shot = new Edge(), flower = new Edge(), intake = new Edge(),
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
    public boolean preSpinToggle() { return up.pressed(pad.dpad_up); }
    public boolean flowerArmToggle() { return flower.pressed(pad.b); }
    public boolean intakeToggle() { return intake.pressed(pad.right_bumper); }
    public boolean resetPosition() { return back.pressed(pad.back); }
    public boolean turretAimToggle() { return turretAim.pressed(pad.x); }

    // ---- hold to drive somewhere (HeldDrives) -------------------------------------------------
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
