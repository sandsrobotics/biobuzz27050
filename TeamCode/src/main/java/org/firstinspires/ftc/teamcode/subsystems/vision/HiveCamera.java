package org.firstinspires.ftc.teamcode.subsystems.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.VisionConfig;

/**
 * The Limelight looking at our HIVE. It does two jobs and NEVER decides the aim (odometry does):
 *
 *  1. AIM CORRECTION: tags on the cell we shoot at give a small correction ({@link #corrector}).
 *  2. WHICH CELL IS UP: tags are on the underside of BOTH cells, so seeing a tag proves nothing by itself.
 *     The up cell's tags are HIGHER. We learn that height while waiting for START (the near cell is up
 *     then), and compare later. Anything unclear gives UNKNOWN. "No tag" never means "tipped".
 *
 * Tags: RED 30-33 far cell, 34-37 near cell. BLUE 38-41 far cell, 42-45 near cell
 * ("far" = away from the audience, "near" = the audience side).
 */
public final class HiveCamera {
    public enum Up { NEAR, FAR, UNKNOWN }

    public final AimCorrector corrector = new AimCorrector();
    private final Limelight3A limelight;
    private final boolean blue;

    // aim correction state
    private double lastStamp = Double.NaN;
    private double lastErrorDeg = Double.NaN;
    private double lastSeenMs = -1e9;
    private double lastResultMs = Double.NaN;   // when the Limelight last sent anything at all
    private String seenIds = "none";
    // up-cell state
    private double upHeight = Double.NaN;
    private String upStatus = "nothing";

    public HiveCamera(HardwareMap map, boolean blue) {
        this.blue = blue;
        limelight = map.tryGet(Limelight3A.class, VisionConfig.LIMELIGHT_NAME);
        if (limelight != null) {
            limelight.setPollRateHz(VisionConfig.POLL_RATE_HZ);
            limelight.pipelineSwitch(VisionConfig.APRILTAG_PIPELINE);
            limelight.start();
        }
    }

    public boolean present() { return limelight != null; }
    /** Seconds since the Limelight last sent a recent result (tags or not). Large = cable, power or network. */
    public double secondsSinceAnyData(double nowMs) { return Double.isNaN(lastResultMs) ? 0.0 : (nowMs - lastResultMs) / 1000.0; }
    public void stop() { if (limelight != null) limelight.stop(); }

    // ---------------------------------------------------------------- tag ownership (pure maths)
    /** Pure and laptop-testable: is this tag on OUR hive? */
    public static boolean isOurs(int id, boolean blue) {
        return blue ? id >= VisionConfig.BLUE_TAG_MIN && id <= VisionConfig.BLUE_TAG_MAX
                : id >= VisionConfig.RED_TAG_MIN && id <= VisionConfig.RED_TAG_MAX;
    }

    /** True if the tag is on the far (rear) cell. */
    public static boolean isFarCell(int id) {
        return (id >= 30 && id <= 33) || (id >= 42 && id <= 45);
    }

    /** True if this tag belongs to the cell we are shooting at (far = true / near = false, by real position). */
    public static boolean matchesCell(int id, boolean blue, boolean farCell) {
        return isOurs(id, blue) && isFarCell(id) == farCell;
    }

    // ---------------------------------------------------------------- 1. aim correction
    /** Call once per loop. nowMs is the clock AimCorrector.record() uses. */
    public void update(double nowMs, boolean farCell) {
        if (limelight == null) return;
        LLResult result = limelight.getLatestResult();
        if (Double.isNaN(lastResultMs)) lastResultMs = nowMs;
        if (result == null) return;
        if (result.getStaleness() < 1500) lastResultMs = nowMs;
        double age = result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency();
        if (age > VisionConfig.MAX_FRAME_AGE_MS) return;
        LLResultTypes.FiducialResult best = null;
        StringBuilder text = new StringBuilder();
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            text.append(tag.getFiducialId()).append(' ');
            if (!matchesCell(tag.getFiducialId(), blue, farCell)) continue;
            if (best == null || tag.getTargetArea() > best.getTargetArea()) best = tag;
        }
        seenIds = text.length() == 0 ? "none" : text.toString().trim();
        if (best == null) return;
        lastSeenMs = nowMs;
        lastErrorDeg = best.getTargetXDegrees();
        double stamp = result.getTimestamp();
        if (stamp == lastStamp) return;           // each frame is used once
        lastStamp = stamp;
        corrector.onFrame(nowMs - age, best.getTargetXDegrees());
    }

    /** Last tx error of a tag on our cell, NaN if never seen. */
    public double lastErrorDegrees() { return lastErrorDeg; }
    public double secondsSinceSeen(double nowMs) { return (nowMs - lastSeenMs) / 1000.0; }
    public String tagsSeen() { return seenIds; }

    // ---------------------------------------------------------------- 2. which cell is up
    /** Call while waiting for START (the near cell is up then): remembers how high the up cell's tags are. */
    public void learnUpCell() { readUpCell(true); }

    /** NEAR / FAR / UNKNOWN. Needs learnUpCell() first and the camera pose entered on the Limelight page. */
    public Up upCell() { return readUpCell(false); }

    private Up readUpCell(boolean learning) {
        LLResult result = limelight == null ? null : limelight.getLatestResult();
        if (result == null || !result.isValid() || result.getStaleness() > VisionConfig.UP_CELL_MAX_AGE_MS) return Up.UNKNOWN;
        Up answer = Up.UNKNOWN;
        StringBuilder text = new StringBuilder();
        int nearFirst = blue ? 42 : 34, farFirst = blue ? 38 : 30;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            int side = (id >= nearFirst && id < nearFirst + 4) ? 1 : (id >= farFirst && id < farFirst + 4) ? -1 : 0;
            if (side == 0 || tag.getTargetPoseRobotSpace() == null) continue;
            double height = DistanceUnit.INCH.fromUnit(
                    tag.getTargetPoseRobotSpace().getPosition().unit,
                    tag.getTargetPoseRobotSpace().getPosition().z);
            text.append(id).append('@').append(Math.round(height)).append("in ");
            if (learning) {
                if (side == 1) upHeight = height;
            } else if (!Double.isNaN(upHeight)) {
                boolean high = height > upHeight - VisionConfig.UP_CELL_LOWER_BY_INCHES;
                answer = (side == 1) == high ? Up.NEAR : Up.FAR;
            }
        }
        if (text.length() > 0) upStatus = text.toString();
        return answer;
    }

    public String status() {
        if (limelight == null) return "no limelight";
        return "tags " + upStatus + (Double.isNaN(upHeight) ? " | NOT calibrated" : " | up height " + Math.round(upHeight));
    }
}
