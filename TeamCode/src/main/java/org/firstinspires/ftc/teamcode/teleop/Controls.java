package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * THE BUTTON MAP. ONE controller. Drive with the sticks. To change a button, edit ONE line below.
 *
 *   LEFT STICK ........ drive: up/down = forward/back, left/right = slide sideways (strafe)
 *   RIGHT STICK X ..... turn
 *
 *   RIGHT TRIGGER ..... SHOOT: tap ONCE for a burst. The flywheels spin up and the turret aims at the hive;
 *                       when both are ready the gates open and the intake feeds for ShotConfig.BURST_SECONDS.
 *                       Tap again to cancel.
 *   LEFT BUMPER ....... hold the gates OPEN by hand (they close when you let go)
 *   RIGHT BUMPER ...... intake (hold)
 *   X ................. reverse the intake (clear a jam)
 *
 *   A ................. drive to the shooting spot (works for whichever hive is up)
 *   (Moving a stick cancels any automatic drive.)
 *   Y ................. tell the robot the OTHER hive is up (fixes its guess)
 *   D-PAD UP .......... flywheel pre-spin on / off      D-PAD DOWN ..... drive to park
 *   D-PAD LEFT/RIGHT .. turret trim                     BACK ........... reset position to the corner
 *   In INIT: D-pad left = RED, D-pad right = BLUE.
 *
 * Nothing depends on how hard you press: the triggers count as pressed past halfway. Only the sticks are analog.
 * Every "...pressed" method remembers the last state, so call each one exactly once per loop.
 */
public final class Controls {
    private static final double STICK_DEADBAND = 0.05;
    private static final double TRIGGER_PRESSED = 0.5;   // a trigger counts as a button pressed past halfway
    private static final double TAKEOVER_STICK = 0.10;   // moving a stick this far cancels an automatic drive

    private final Gamepad pad;
    private final Edge a = new Edge(), y = new Edge(), up = new Edge(), down = new Edge(),
            left = new Edge(), right = new Edge(), back = new Edge(), shot = new Edge();

    public Controls(Gamepad pad) { this.pad = pad; }

    // ---- driving (sticks) ---------------------------------------------------------------------
    public double forward() { return deadband(-pad.left_stick_y); }     // stick up = forward
    public double strafe() { return deadband(-pad.left_stick_x); }      // stick right = slide right
    public double turn() { return deadband(-pad.right_stick_x); }       // stick right = turn right

    // ---- held buttons -------------------------------------------------------------------------
    public boolean intake() { return pad.right_bumper; }
    public boolean holdGateOpen() { return pad.left_bumper; }
    public boolean reverseIntake() { return pad.x; }

    // ---- pressed once -------------------------------------------------------------------------
    public boolean shootBurst() { return shot.pressed(pad.right_trigger > TRIGGER_PRESSED); }   // tap: starts (or cancels) a burst
    public boolean goToShootingSpot() { return a.pressed(pad.a); }
    public boolean otherHiveUp() { return y.pressed(pad.y); }
    public boolean preSpinToggle() { return up.pressed(pad.dpad_up); }
    public boolean park() { return down.pressed(pad.dpad_down); }
    public boolean trimLeft() { return left.pressed(pad.dpad_left); }
    public boolean trimRight() { return right.pressed(pad.dpad_right); }
    public boolean resetPosition() { return back.pressed(pad.back); }

    // ---- INIT only ----------------------------------------------------------------------------
    public boolean chooseRed() { return pad.dpad_left; }
    public boolean chooseBlue() { return pad.dpad_right; }

    // ---- helpers ------------------------------------------------------------------------------
    /** True if the driver is steering: takes over from an automatic drive. */
    public boolean driverIsSteering() {
        return Math.abs(forward()) > TAKEOVER_STICK || Math.abs(turn()) > TAKEOVER_STICK || Math.abs(strafe()) > TAKEOVER_STICK;
    }

    public void rumble(int ms) { pad.rumble(ms); }

    private static double deadband(double v) { return Math.abs(v) < STICK_DEADBAND ? 0.0 : v; }

    /** Remembers the previous state of one button so a press counts once. */
    private static final class Edge {
        private boolean previous;
        boolean pressed(boolean now) { boolean r = now && !previous; previous = now; return r; }
    }
}
