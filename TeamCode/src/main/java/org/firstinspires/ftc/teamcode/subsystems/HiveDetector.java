package org.firstinspires.ftc.teamcode.subsystems;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

/**
 * Reads the four BioBuzz hives with "Webcam 1" using AprilTags:
 *
 *   BLUE_AUDIENCE, BLUE_SCORING, RED_AUDIENCE, RED_SCORING
 *
 * Each hive has its own AprilTag. A hive is UP when its tag appears above
 * UP_Y_THRESHOLD in the image (smaller Y), DOWN when below it, UNKNOWN if its tag
 * has not been seen recently.
 *
 * Usage:
 *   HiveDetector hive = new HiveDetector(hardwareMap);
 *   ... loop: hive.update();
 *             hive.getState(HiveDetector.Hive.BLUE_AUDIENCE);
 *             hive.isUp(HiveDetector.Hive.RED_SCORING);
 *   hive.close();
 *
 * To also stream the camera to Panels, pass extra processors to the constructor.
 */
public class HiveDetector {

    public static final String WEBCAM_NAME = "Webcam 1";

    public enum Hive {
        // PLACEHOLDER tag IDs: set these to the real AprilTag IDs on each hive.
        BLUE_AUDIENCE(11),
        BLUE_SCORING(12),
        RED_AUDIENCE(13),
        RED_SCORING(14);

        public final int tagId;
        Hive(int tagId) { this.tagId = tagId; }
    }

    public enum State { UP, DOWN, UNKNOWN }

    /** Tag center Y (px, 640x480 frame) above which (smaller Y) a hive counts as UP. Tune. */
    public static final double UP_Y_THRESHOLD = 240;
    /** Set true if the camera is mounted so that "up" is toward larger image Y. */
    public static final boolean FLIP_Y = false;
    /** Ignore a hive's last reading once its tag has been unseen this long. */
    public static final long STALE_MS = 500;

    private final VisionPortal portal;
    private final AprilTagProcessor aprilTag;

    private final State[] states = new State[Hive.values().length];
    private final double[] tagY = new double[Hive.values().length];
    private final long[] lastSeenMs = new long[Hive.values().length];

    public HiveDetector(HardwareMap hardwareMap, VisionProcessor... extraProcessors) {
        for (int i = 0; i < states.length; i++) {
            states[i] = State.UNKNOWN;
            tagY[i] = Double.NaN;
        }

        aprilTag = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .build();

        VisionPortal.Builder builder = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, WEBCAM_NAME))
                .setCameraResolution(new Size(640, 480))
                .addProcessor(aprilTag);
        for (VisionProcessor p : extraProcessors) builder.addProcessor(p);
        portal = builder.build();
    }

    /** Re-read the camera. Call once per loop. */
    public void update() {
        long now = System.currentTimeMillis();

        for (AprilTagDetection detection : aprilTag.getDetections()) {
            if (!(detection instanceof AprilTagSingleDetection)) continue;
            AprilTagSingleDetection d = (AprilTagSingleDetection) detection;
            for (Hive h : Hive.values()) {
                if (d.id == h.tagId) {
                    int i = h.ordinal();
                    tagY[i] = d.center.y;
                    lastSeenMs[i] = now;
                    boolean up = FLIP_Y ? d.center.y > UP_Y_THRESHOLD : d.center.y < UP_Y_THRESHOLD;
                    states[i] = up ? State.UP : State.DOWN;
                }
            }
        }

        for (int i = 0; i < states.length; i++) {
            if (states[i] != State.UNKNOWN && now - lastSeenMs[i] > STALE_MS) {
                states[i] = State.UNKNOWN;
                tagY[i] = Double.NaN;
            }
        }
    }

    public State getState(Hive hive) { return states[hive.ordinal()]; }

    public boolean isUp(Hive hive) { return getState(hive) == State.UP; }

    public boolean isDown(Hive hive) { return getState(hive) == State.DOWN; }

    /** Tag center Y in the image, NaN if not currently seen. For tuning UP_Y_THRESHOLD. */
    public double getTagY(Hive hive) { return tagY[hive.ordinal()]; }

    public VisionPortal getPortal() { return portal; }

    public void close() { portal.close(); }
}
