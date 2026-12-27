package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveWebcam;

/**
 * TURRET AUTO AIM MATHS (settings: config/TurretConfig "auto aim"). Used by CameraAimTeleOp and VKTelOp.
 *
 * Each camera frame, together with the robot pose and turret angle at the moment the frame was TAKEN,
 * gives the hive cell's spot on the field. The hive doesn't move, so the spots are averaged into one
 * steady spot. {@link #turretTarget()} then points from where the robot is NOW (plus a little lead for
 * the servo delay) to that spot, so driving, strafing and turning are followed every loop from odometry
 * without waiting for the camera, and the turret stays on the cell when it leaves view.
 *
 * Pose units: inches, heading in degrees counterclockwise (left turn = +), in ANY fixed frame (the
 * Pinpoint's own frame or Pedro's field frame); the spot is learned in the same frame.
 */
public final class TurretAim {
    private static final int HISTORY_SIZE = 64;
    /** Velocity smoothing for the lead (0-1): higher follows changes faster but is noisier. */
    private static final double VELOCITY_SMOOTHING = 0.3;
    /** The first frames of a new spot are averaged evenly (one noisy first frame can't set it). */
    private static final int SETTLE_FRAMES = 5;

    // the cell's spot
    private boolean haveCell, fromCamera;
    private double cellX, cellY;
    private int outliersInRow, framesUsed, framesSkipped, framesSinceSet;
    private String lastSkip = "-";
    private double cameraErrorDeg, lastMissIn, lastSeenMs = -1e9;

    // pose now, and its rate of change
    private double nowMs, x, y, heading, vx, vy, turnRate;
    private boolean havePose;

    // recent poses and turret angles, to match a camera frame to the moment it was taken
    private final double[] hMs = new double[HISTORY_SIZE];
    private final double[] hX = new double[HISTORY_SIZE];
    private final double[] hY = new double[HISTORY_SIZE];
    private final double[] hHeading = new double[HISTORY_SIZE];
    private final double[] hTurnRate = new double[HISTORY_SIZE];
    private final double[] hTurret = new double[HISTORY_SIZE];
    private final double[] hTurretLag = new double[HISTORY_SIZE];
    private int historyNext, historyCount;

    /**
     * Once per loop. turretDeg / turretTargetDeg are the turret's estimated angle and its current target
     * (clockwise from straight ahead). frame = this loop's new camera sighting of our cell, or null.
     */
    public void update(double nowMs, double xIn, double yIn, double headingDeg,
                       double turretDeg, double turretTargetDeg, HiveWebcam.Target frame) {
        if (havePose) {
            double dt = (nowMs - this.nowMs) / 1000.0;
            if (dt > 1e-3 && dt < 0.5) {
                vx += VELOCITY_SMOOTHING * ((xIn - x) / dt - vx);
                vy += VELOCITY_SMOOTHING * ((yIn - y) / dt - vy);
                turnRate += VELOCITY_SMOOTHING * (wrap(headingDeg - heading) / dt - turnRate);
            }
        }
        this.nowMs = nowMs;
        x = xIn;
        y = yIn;
        heading = headingDeg;
        havePose = true;

        hMs[historyNext] = nowMs;
        hX[historyNext] = x;
        hY[historyNext] = y;
        hHeading[historyNext] = heading;
        hTurnRate[historyNext] = turnRate;
        hTurret[historyNext] = turretDeg;
        hTurretLag[historyNext] = turretTargetDeg - turretDeg;
        historyNext = (historyNext + 1) % HISTORY_SIZE;
        if (historyCount < HISTORY_SIZE) historyCount++;

        if (frame != null) {
            lastSeenMs = nowMs;
            useFrame(frame);
        }
    }

    /** A starting guess for the spot (e.g. from the field map) until the camera sees the cell. */
    public void seed(double fx, double fy) {
        forget();
        cellX = fx;
        cellY = fy;
        haveCell = true;
    }

    /** Forget the spot; the camera finds it again. */
    public void forget() {
        haveCell = false;
        fromCamera = false;
        cameraErrorDeg = 0.0;
        lastMissIn = 0.0;
        outliersInRow = 0;
        lastSeenMs = -1e9;
    }

    public boolean hasCell() { return haveCell; }
    /** The spot, in the pose frame (valid when hasCell()). */
    public double cellX() { return cellX; }
    public double cellY() { return cellY; }
    /** True once the camera has confirmed the spot (not just a field-map guess). */
    public boolean cameraConfirmed() { return fromCamera; }
    public boolean seenWithin(double seconds) { return nowMs - lastSeenMs < seconds * 1000.0; }
    /** From the last camera frame: how much further the turret should have turned (+ = right), degrees. */
    public double cameraErrorDeg() { return cameraErrorDeg; }

    /** Turret angle (clockwise from straight ahead) that points at the spot, a moment ahead of now. */
    public double turretTarget() {
        double lead = TurretConfig.LEAD_S;
        double h = heading + turnRate * lead;
        double[] p = pivot(x + vx * lead, y + vy * lead, Math.toRadians(h));
        return wrap(h - Math.toDegrees(Math.atan2(cellY - p[1], cellX - p[0]))) + TurretConfig.AIM_TRIM_DEG;
    }

    /** Turret pivot to the spot, inches (NaN without a spot). */
    public double distanceIn() {
        if (!haveCell) return Double.NaN;
        double[] p = pivot(x, y, Math.toRadians(heading));
        return Math.hypot(cellX - p[0], cellY - p[1]);
    }

    public String debugFrames() {
        return String.format("%d used / %d skipped (last skip: %s), frame vs spot %.1f in",
                framesUsed, framesSkipped, lastSkip, lastMissIn);
    }

    public String debugSpot() {
        return haveCell ? String.format("x %.1f, y %.1f in (%s)", cellX, cellY, fromCamera ? "camera" : "field map guess") : "-";
    }

    // ------------------------------------------------------------------------------------------
    private void useFrame(HiveWebcam.Target t) {
        int i = historyAt(nowMs - t.ageMs);
        if (Math.abs(hTurnRate[i]) > TurretConfig.MAX_TURN_RATE_FOR_CAMERA) { skip("robot turning fast"); return; }
        if (Math.abs(hTurretLag[i]) > TurretConfig.MAX_TURRET_LAG_FOR_CAMERA) { skip("turret still moving"); return; }

        double headingRad = Math.toRadians(hHeading[i]);
        double[] pivot = pivot(hX[i], hY[i], headingRad);
        // Direction the turret (and camera) faced, counterclockwise. The turret angle is clockwise.
        double c = headingRad - Math.toRadians(hTurret[i]);
        double cos = Math.cos(c), sin = Math.sin(c);
        // The lens, offset from the pivot. "Right" of a direction c is (sin c, -cos c).
        double camX = pivot[0] + TurretConfig.CAMERA_FORWARD_IN * cos + TurretConfig.CAMERA_RIGHT_IN * sin;
        double camY = pivot[1] + TurretConfig.CAMERA_FORWARD_IN * sin - TurretConfig.CAMERA_RIGHT_IN * cos;
        // Level the reading if the camera is tipped up, then step out to the cell.
        double pitch = Math.toRadians(TurretConfig.CAMERA_PITCH_DEG);
        double forward = t.forwardIn * Math.cos(pitch) - t.upIn * Math.sin(pitch);
        double mx = camX + forward * cos + t.rightIn * sin;
        double my = camY + forward * sin - t.rightIn * cos;

        double wanted = wrap(hHeading[i] - Math.toDegrees(Math.atan2(my - pivot[1], mx - pivot[0])))
                + TurretConfig.AIM_TRIM_DEG;
        cameraErrorDeg = wrap(wanted - hTurret[i]);

        if (!haveCell || !fromCamera) {        // first camera sighting replaces any field-map guess
            setCell(mx, my);
            return;
        }
        lastMissIn = Math.hypot(mx - cellX, my - cellY);
        if (framesSinceSet < SETTLE_FRAMES) {  // still settling: plain average, no outlier test yet
            framesSinceSet++;
            framesUsed++;
            cellX += (mx - cellX) / framesSinceSet;
            cellY += (my - cellY) / framesSinceSet;
            return;
        }
        if (lastMissIn > TurretConfig.OUTLIER_IN) {
            // One bad reading is ignored; several in a row mean the odometry slipped, so start over from here.
            if (++outliersInRow >= TurretConfig.OUTLIER_RESET_FRAMES) setCell(mx, my);
            else skip("far from the average");
            return;
        }
        outliersInRow = 0;
        framesUsed++;
        cellX += TurretConfig.CELL_SMOOTHING * (mx - cellX);
        cellY += TurretConfig.CELL_SMOOTHING * (my - cellY);
    }

    private void setCell(double mx, double my) {
        cellX = mx;
        cellY = my;
        haveCell = true;
        fromCamera = true;
        framesSinceSet = 1;
        outliersInRow = 0;
        lastMissIn = 0.0;
        framesUsed++;
    }

    private void skip(String why) {
        framesSkipped++;
        lastSkip = why;
    }

    /** The turret pivot's position for a robot pose. "Left" of heading h is (-sin h, cos h). */
    private static double[] pivot(double rx, double ry, double headingRad) {
        double cos = Math.cos(headingRad), sin = Math.sin(headingRad);
        return new double[]{
                rx + TurretConfig.PIVOT_FORWARD_IN * cos - TurretConfig.PIVOT_LEFT_IN * sin,
                ry + TurretConfig.PIVOT_FORWARD_IN * sin + TurretConfig.PIVOT_LEFT_IN * cos};
    }

    /** Newest saved loop at or before timeMs (the oldest one if none is that old). */
    private int historyAt(double timeMs) {
        int i = (historyNext - 1 + HISTORY_SIZE) % HISTORY_SIZE;
        for (int n = 1; n < historyCount && hMs[i] > timeMs; n++) i = (i - 1 + HISTORY_SIZE) % HISTORY_SIZE;
        return i;
    }

    private static double wrap(double deg) {
        while (deg > 180.0) deg -= 360.0;
        while (deg <= -180.0) deg += 360.0;
        return deg;
    }
}
