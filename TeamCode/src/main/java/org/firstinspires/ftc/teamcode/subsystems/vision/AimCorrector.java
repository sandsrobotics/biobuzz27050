package org.firstinspires.ftc.teamcode.subsystems.vision;

import org.firstinspires.ftc.teamcode.config.VisionConfig;

/**
 * Odometry ALWAYS aims the turret; the camera only nudges it. This class holds that nudge ("bias",
 * degrees) and updates it from camera frames, correcting for the frame's age: the turret angle and
 * the odometry's predicted bearing are looked up AT THE MOMENT THE FRAME WAS TAKEN.
 *
 * When the tag is lost nothing happens: the bias is simply kept, and because the odometry keeps
 * following the robot's gyro heading, the aim keeps pointing at the HIVE ("gyro hold").
 * No FTC imports: laptop-testable. Angles: degrees, positive = left of the robot's front.
 */
public final class AimCorrector {
    private final double[] time = new double[VisionConfig.HISTORY_SIZE];
    private final double[] turret = new double[VisionConfig.HISTORY_SIZE];
    private final double[] odo = new double[VisionConfig.HISTORY_SIZE];
    private int next, count;
    private double bias;
    private boolean everCorrected;
    private int accepted, rejected;

    /** Call every loop with the turret angle that was commanded and the bearing odometry wanted. */
    public void record(double timeMs, double turretDeg, double odometryBearingDeg) {
        time[next] = timeMs; turret[next] = turretDeg; odo[next] = odometryBearingDeg;
        next = (next + 1) % time.length;
        if (count < time.length) count++;
    }

    private int indexAt(double timeMs) {
        int best = -1; double bestDiff = Double.MAX_VALUE;
        for (int i = 0; i < count; i++) {
            double d = Math.abs(time[i] - timeMs);
            if (d < bestDiff) { bestDiff = d; best = i; }
        }
        return best;
    }

    /**
     * A new camera frame of a tag on the cell we are aiming at.
     * @param frameTimeMs when the picture was taken (now minus its age), same clock as record()
     * @param txDegrees   Limelight tx: positive = target RIGHT of the crosshair
     * @return true if the frame moved the bias
     */
    public boolean onFrame(double frameTimeMs, double txDegrees) {
        int i = VisionConfig.LATENCY_COMPENSATION ? indexAt(frameTimeMs) : (count == 0 ? -1 : (next - 1 + time.length) % time.length);
        if (i < 0) return false;
        double error = txDegrees - VisionConfig.AIM_TARGET_TX_DEGREES;
        if (Math.abs(error) < VisionConfig.TX_DEADBAND_DEGREES && everCorrected) return false;
        // Where the tag REALLY was (left-positive, in the robot frame) when the picture was taken.
        double cameraAxis = (VisionConfig.CAMERA_ON_TURRET ? turret[i] : 0.0) - VisionConfig.CAMERA_YAW_OFFSET_DEGREES;
        double trueBearing = cameraAxis - error;
        double measuredBias = wrap(trueBearing - odo[i]);
        if (Math.abs(measuredBias) > VisionConfig.MAX_VISION_CORRECTION_DEGREES) { rejected++; return false; }
        bias += VisionConfig.VISION_GAIN * (measuredBias - bias);
        everCorrected = true;
        accepted++;
        return true;
    }

    public double bias() { return bias; }
    public boolean hasCorrection() { return everCorrected; }
    public int accepted() { return accepted; }
    public int rejected() { return rejected; }
    public void reset() { bias = 0; everCorrected = false; count = 0; next = 0; accepted = rejected = 0; }

    static double wrap(double deg) {
        double d = ((deg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
        return d;
    }
}
