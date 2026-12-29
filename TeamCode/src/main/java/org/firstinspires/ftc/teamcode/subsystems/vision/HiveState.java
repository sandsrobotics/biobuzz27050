package org.firstinspires.ftc.teamcode.subsystems.vision;

import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.VisionConfig;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveCamera.Up;

/**
 * WHICH OF OUR TWO CELLS IS UP? One answer for the auto and VKTelOp: {@link #farUp()}.
 * It always has an answer: a guess (the match starts with the near cell up, then we count our own balls, or the
 * driver presses Y), and the cameras correct that guess whenever they clearly see something else.
 *
 * How the turret webcam tells: both cells carry tags underneath, and the UP cell sits higher. Two cells in one frame are
 * compared with each other. One cell alone is compared with the heights learned before the match (near cell up).
 * Unclear pictures are ignored, so a bad camera can never do worse than the guess.
 * The camera's tilt matters: a wrong one makes far tags look too low. It is learned in INIT (HiveWebcam.learnTilt), and until
 * it is known the webcam is not asked.
 */
public final class HiveState {
    /** The camera must keep saying the same thing this long (the HIVE swings, single frames can be wrong). */
    private static final double CONFIRM_MS = 300;
    private static final int CONFIRM_READINGS = 3;
    private static final double STREAK_EXPIRES_MS = 1500;
    /** After the driver presses Y, the camera keeps quiet this long. */
    private static final double DRIVER_WINS_MS = 5000;
    /** After our own shot, let the HIVE finish swinging before looking. */
    private static final double SWING_MS = 800;
    /** Extra height needed per inch that one cell is further away than the other: covers a 10 degree tilt error. */
    private static final double TILT_ERROR = 0.17;
    /** One cell alone only counts from about the distance where its height was learned. */
    private static final double SAME_DISTANCE_IN = 10;

    /** What a cell looks like when it is up / down: {height, distance}. Static: the auto teaches the TeleOp. */
    private static double[] upLooks, downLooks;
    /** The steady look of our near / far cell from about here, and how many frames in a row it looked different. */
    private final double[][] steady = new double[2][];
    private final int[] changed = new int[2];

    private final boolean blue;
    private boolean farUp;
    private double balls = FieldConfig.NECTAR_IN_UP_CELL;    // our guess of what lies in the up cell
    private Up streak = Up.UNKNOWN;
    private int streakCount, lastFrame;
    private double streakStartMs, streakLastMs, quietUntilMs = -1;
    private String source = "expected";

    public HiveState(boolean blue, boolean farUp) {
        this.blue = blue;
        this.farUp = farUp;
    }

    /** True = our FAR cell is up, false = our NEAR cell (near = the one by our GARDEN). */
    public boolean farUp() { return farUp; }
    public String summary() { return (farUp ? "FAR" : "NEAR") + " cell is up (" + source + ")"; }

    /** We just shot a full load at the up cell: guess whether that tipped it. */
    public void shotLoad(int count, double nowMs) {
        quietUntilMs = nowMs + SWING_MS;
        balls += count;
        if (balls >= FieldConfig.BALLS_TO_TIP) set(!farUp, "counted");
    }

    /** The driver says the other cell is up. */
    public void driverFlip(double nowMs) {
        set(!farUp, "driver");
        quietUntilMs = nowMs + DRIVER_WINS_MS;
    }

    /** Every loop, with what the cameras say right now (see {@link #look}). True if this changed the answer. */
    public boolean update(double nowMs, Up seen) {
        if (seen == Up.UNKNOWN || nowMs < quietUntilMs) return false;
        if (seen != streak || nowMs - streakLastMs > STREAK_EXPIRES_MS) {
            streak = seen;
            streakCount = 0;
            streakStartMs = nowMs;
        }
        streakLastMs = nowMs;
        if (++streakCount < CONFIRM_READINGS || nowMs - streakStartMs < CONFIRM_MS) return false;
        boolean far = seen == Up.FAR;
        if (far == farUp) { source = "camera"; return false; }
        set(far, "camera");
        return true;
    }

    private void set(boolean far, String why) {
        farUp = far;
        source = why;
        balls = 0;
        streak = Up.UNKNOWN;
    }

    /** One look through the cameras. UNKNOWN = nothing new or not clear. */
    public Up look(HiveWebcam webcam, HiveCamera limelight) {
        Up up = lookWebcam(webcam);
        return up != Up.UNKNOWN ? up : limelight.upCell();
    }

    private Up lookWebcam(HiveWebcam webcam) {
        if (!HiveWebcam.tiltKnown() || webcam.frames() == lastFrame) return Up.UNKNOWN;
        lastFrame = webcam.frames();
        double[] near = webcam.looks(cell(false)), far = webcam.looks(cell(true));
        noticeTip(0, near);
        noticeTip(1, far);
        if (near != null && far != null) {
            double higher = near[0] - far[0];
            if (Math.abs(higher) >= VisionConfig.UP_CELL_LOWER_BY_INCHES / 2 + TILT_ERROR * Math.abs(near[1] - far[1])) {
                upLooks = higher > 0 ? near : far;
                downLooks = higher > 0 ? far : near;
                return higher > 0 ? Up.NEAR : Up.FAR;
            }
        }
        Boolean nearUp = near == null ? null : looksUp(near), farIsUp = far == null ? null : looksUp(far);
        if (nearUp != null && farIsUp != null && nearUp.equals(farIsUp)) return Up.UNKNOWN;   // they can't both be up or down
        if (nearUp != null) return nearUp ? Up.NEAR : Up.FAR;
        return farIsUp == null ? Up.UNKNOWN : farIsUp ? Up.FAR : Up.NEAR;
    }

    /** A cell that rises or drops while we look at it from the same distance has tipped: now both looks are known. */
    private void noticeTip(int cell, double[] seen) {
        if (seen == null) return;
        double[] was = steady[cell];
        if (was == null || Math.abs(seen[1] - was[1]) > SAME_DISTANCE_IN) {
            steady[cell] = seen;
            changed[cell] = 0;
            return;
        }
        double rise = seen[0] - was[0];
        if (Math.abs(rise) < 0.6 * VisionConfig.UP_CELL_LOWER_BY_INCHES + TILT_ERROR * Math.abs(seen[1] - was[1])) {
            changed[cell] = 0;
        } else if (++changed[cell] >= CONFIRM_READINGS) {
            upLooks = rise > 0 ? seen : was;
            downLooks = rise > 0 ? was : seen;
            steady[cell] = seen;
            changed[cell] = 0;
        }
    }

    /** Is this lone cell up? null = can't tell. */
    private static Boolean looksUp(double[] seen) {
        double step = VisionConfig.UP_CELL_LOWER_BY_INCHES;
        boolean vsUp = upLooks != null && Math.abs(seen[1] - upLooks[1]) <= SAME_DISTANCE_IN;
        boolean vsDown = downLooks != null && Math.abs(seen[1] - downLooks[1]) <= SAME_DISTANCE_IN;
        if (!vsUp && !vsDown) return null;
        // The learned look from the nearest distance decides.
        double upOff = vsUp ? Math.abs(seen[1] - upLooks[1]) : 1e9, downOff = vsDown ? Math.abs(seen[1] - downLooks[1]) : 1e9;
        if (vsUp && vsDown) step = Math.max(step, upLooks[0] - downLooks[0]);      // the real difference, once seen
        double above = seen[0] - (upOff <= downOff ? upLooks[0] - step / 2 : downLooks[0] + step / 2);
        return Math.abs(above) < step / 4 + TILT_ERROR * Math.min(upOff, downOff) ? null : (Boolean) (above > 0);
    }

    /** While waiting for START of the AUTO, when the near cell is up for sure (manual 10.3.1): learn what up and down look like. */
    public void learnBeforeMatch(HiveWebcam webcam, HiveCamera limelight, double[] at) {
        learnTilt(webcam, at);
        double[] near = webcam.looks(cell(false)), far = webcam.looks(cell(true));
        if (near != null) upLooks = near;
        if (far != null) downLooks = far;
        limelight.learnUpCell();
    }

    /** In INIT, standing still at a known pose {x, y} on the real field, turret straight: work out the camera's tilt. */
    public void learnTilt(HiveWebcam webcam, double[] at) {
        double[] near = FieldConfig.cell(blue, false), far = FieldConfig.cell(blue, true);
        double toNear = Math.hypot(near[0] - at[0], near[1] - at[1]), toFar = Math.hypot(far[0] - at[0], far[1] - at[1]);
        webcam.learnTilt(cell(toFar < toNear), Math.min(toNear, toFar));     // the closer cell gives the better answer
    }

    /** The webcam's name for our near / far cell. */
    public HiveWebcam.Cell cell(boolean far) {
        return FieldConfig.isRear(blue, far) ? HiveWebcam.Cell.SCOREBOARD : HiveWebcam.Cell.AUDIENCE;
    }

    /** For the Driver Station: the height of each cell, to check the camera by hand-tipping the HIVE. */
    public String heights(HiveWebcam webcam) {
        return "near " + text(webcam.looks(cell(false))) + ", far " + text(webcam.looks(cell(true))) + HiveWebcam.tiltText();
    }

    private static String text(double[] looks) {
        return looks == null ? "not seen" : String.format(java.util.Locale.US, "%.0f in high", looks[0]);
    }
}
