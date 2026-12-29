package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * THE BUTTON MAP. ONE controller. Drive with the sticks. To change a button, edit ONE line below.
 *
 *   LEFT STICK ........ drive: up/down = forward/back, left/right = slide sideways (strafe)
 *   RIGHT STICK X ..... turn
 *
 *   RIGHT TRIGGER ..... SHOOT: tap ONCE for a burst. The flywheels spin up; turn the robot to face the hive;
 *                       when both are ready the gates open and the intake feeds for ShotConfig.BURST_SECONDS.
 *                       Tap again to cancel.
 *   LEFT BUMPER ....... hold the gates OPEN by hand (they close when you let go)
 *   RIGHT BUMPER ...... intake on / off (tap to toggle)
 *   B ................. flower arm down / up (toggle)
 *
 *   A ................. drive to the shooting spot (works for whichever hive is up)
 *   (Moving a stick cancels any automatic drive.)
 *   Y ................. tell the robot the OTHER hive is up (fixes its guess)
 *   D-PAD UP .......... flywheel pre-spin on / off      D-PAD DOWN ..... drive to park
 *   D-PAD LEFT/RIGHT .. choose alliance in INIT         BACK ........... reset pose to the start location
 *   In INIT: D-pad left = RED, D-pad right = BLUE.
 *
 *   VKTelOp CHANGES (turret robot; everything above stays the same unless listed here):
 *   RIGHT TRIGGER ..... SHOOT: flywheels always spinning; tap = open blocker, wait, feed every ball, close
 *   LEFT BUMPER ....... not used (no hand blocker button)
 *   X ................. turret auto aim on / off (starts ON). Turning it back ON re-finds the hive:
 *                       if the aim drifts, tap X twice.
 *   LEFT TRIGGER + RIGHT STICK X .. auto aim OFF: turn the turret by hand (the robot does not turn)
 *   BACK .............. tap = drive to the start spot; HOLD 1 s = reset pose there (odometry drifted)
 *   D-PAD UP .......... not used: the flywheels spin by themselves once you have intaked
 *   A ................. drives to the shooting spot WITHOUT turning (the turret aims)
 *   In INIT: D-pad up = start on the SCORING side, D-pad down = start on the AUDIENCE side.
 *
 * Nothing depends on how hard you press: the triggers count as pressed past halfway. Only the sticks are analog.
 * Every "...pressed" method remembers the last state, so call each one exactly once per loop.
 */
public final class Controls {
    private static final double STICK_DEADBAND = 0.05;
    private static final double TRIGGER_PRESSED = 0.5;   // a trigger counts as a button pressed past halfway
    private static final double TAKEOVER_STICK = 0.30;   // pushing a stick this far (not drift) cancels an automatic drive

    private final Gamepad pad;
    private final Edge a = new Edge(), y = new Edge(), up = new Edge(), down = new Edge(),
            back = new Edge(), shot = new Edge(), flower = new Edge(), intake = new Edge(),
            turretAim = new Edge();

    public Controls(Gamepad pad) { this.pad = pad; }

    // ---- driving (sticks) ---------------------------------------------------------------------
    public double forward() { return deadband(-pad.left_stick_y); }     // stick up = forward
    public double strafe() { return deadband(-pad.left_stick_x); }      // stick right = slide right
    public double turn() { return deadband(-pad.right_stick_x); }       // stick right = turn right

    // ---- held buttons -------------------------------------------------------------------------
    public boolean holdGateOpen() { return pad.left_bumper; }

    // ---- pressed once -------------------------------------------------------------------------
    public boolean shootBurst() { return shot.pressed(pad.right_trigger > TRIGGER_PRESSED); }   // tap: starts (or cancels) a burst
    public boolean goToShootingSpot() { return a.pressed(pad.a); }
    public boolean otherHiveUp() { return y.pressed(pad.y); }
    public boolean preSpinToggle() { return up.pressed(pad.dpad_up); }
    public boolean park() { return down.pressed(pad.dpad_down); }
    public boolean flowerArmToggle() { return flower.pressed(pad.b); }
    public boolean intakeToggle() { return intake.pressed(pad.right_bumper); }
    public boolean resetPosition() { return back.pressed(pad.back); }
    public boolean turretAimToggle() { return turretAim.pressed(pad.x); }

    // ---- VKTelOp held -------------------------------------------------------------------------
    public boolean backHeld() { return pad.back; }                                   // tap vs hold is timed by the OpMode
    public boolean turretByHand() { return pad.left_trigger > TRIGGER_PRESSED; }     // left trigger: right stick turns the turret
    public double turretStick() { return deadband(pad.right_stick_x); }             // stick right = turret right

    // ---- INIT only ----------------------------------------------------------------------------
    public boolean chooseRed() { return pad.dpad_left; }
    public boolean chooseBlue() { return pad.dpad_right; }
    public boolean chooseAudienceStart() { return pad.dpad_down; }   // VKTelOp: robot starts at the audience wall
    public boolean chooseScoringStart() { return pad.dpad_up; }      // VKTelOp: robot starts at the scoring (rear) wall

    // ---- helpers ------------------------------------------------------------------------------
    /** True if the driver is steering: takes over from an automatic drive. */
    public boolean driverIsSteering() { return isSteering(forward(), strafe(), turn()); }

    /** True if these stick values are a deliberate push (not drift). */
    public static boolean isSteering(double forward, double strafe, double turn) {
        return Math.abs(forward) > TAKEOVER_STICK || Math.abs(turn) > TAKEOVER_STICK || Math.abs(strafe) > TAKEOVER_STICK;
    }

    public void rumble(int ms) { pad.rumble(ms); }

    private static double deadband(double v) { return Math.abs(v) < STICK_DEADBAND ? 0.0 : v; }

    /** Remembers the previous state of one button so a press counts once. */
    private static final class Edge {
        private boolean previous;
        boolean pressed(boolean now) { boolean r = now && !previous; previous = now; return r; }
    }
}
