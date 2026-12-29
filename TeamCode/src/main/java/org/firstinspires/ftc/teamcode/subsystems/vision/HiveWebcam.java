package org.firstinspires.ftc.teamcode.subsystems.vision;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.config.VisionConfig;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * ======================================================================================
 *                 HIVE WEBCAM (the turret camera; settings in config/VisionConfig)
 * ======================================================================================
 * A plain USB webcam on the TURRET, read with the FTC SDK's OpenCV AprilTag finder
 * (VisionPortal + AprilTagProcessor). The SDK already knows the BioBuzz hive tags: each
 * hive CELL is a "cluster" of 4 tags, and the SDK gives one pose for the whole cell.
 *
 * Each alliance's hive has two cells. You pick which one to score on:
 *   AUDIENCE    the cell on the audience side
 *   SCOREBOARD  the cell on the scoring table / scoreboard side (the SDK calls it "SCORING")
 *
 *   Cell (SDK name)     Tag IDs
 *   RED SCORING         30-33
 *   RED AUDIENCE        34-37
 *   BLUE AUDIENCE       38-41    <- note BLUE is the other way round from RED
 *   BLUE SCORING        42-45
 *
 * Only the 4 tags of the cell you picked are ever used, so the turret can't lock onto the
 * wrong cell or the other alliance's hive.
 *
 * USE:
 *   HiveWebcam hive = new HiveWebcam(hardwareMap, redAlliance);
 *   loop: HiveWebcam.Target t = hive.update(cell);   // null = no new frame, or cell not seen
 *   end:  hive.close();
 * ======================================================================================
 */
public class HiveWebcam {

    public enum Cell {
        AUDIENCE("AUDIENCE"), SCOREBOARD("SCORING");
        /** The word the SDK uses in the cluster name. */
        final String sdkWord;
        Cell(String sdkWord) { this.sdkWord = sdkWord; }
    }

    // Camera settings: config/VisionConfig, "HIVE WEBCAM".
    /** Frames older than this when we read them are ignored. */
    public static final double MAX_FRAME_AGE_MS = VisionConfig.MAX_FRAME_AGE_MS;

    /** One sighting of the cell we are scoring on. */
    public static final class Target {
        /** Camera to cell centre, degrees. Positive = the cell is to the LEFT (FTC convention). */
        public final double bearingDeg;
        /** Cell centre in the camera's frame, inches: right, forward (along the lens) and up. */
        public final double rightIn, forwardIn, upIn;
        /** Straight-line camera to cell distance, inches. */
        public final double rangeIn;
        /** How old the camera frame was when we read it, ms. */
        public final double ageMs;
        /** What we used: the SDK's whole-cell pose, or the average of single tags. */
        public final String source;

        Target(double rightIn, double forwardIn, double upIn, double ageMs, String source) {
            // An upside-down camera sees right/left and up/down swapped.
            if (VisionConfig.HIVE_WEBCAM_UPSIDE_DOWN) {
                rightIn = -rightIn;
                upIn = -upIn;
            }
            this.rightIn = rightIn;
            this.forwardIn = forwardIn;
            this.upIn = upIn;
            this.bearingDeg = Math.toDegrees(Math.atan2(-rightIn, forwardIn));
            this.rangeIn = Math.sqrt(rightIn * rightIn + forwardIn * forwardIn + upIn * upIn);
            this.ageMs = ageMs;
            this.source = source;
        }
    }

    private final boolean redAlliance;
    private final VisionPortal portal;   // null = webcam not in the Robot Configuration
    private final AprilTagProcessor tags;
    private boolean settingsDone = false;
    private String seen = "none";
    private boolean otherCellSeen = false;
    private int frames;                                               // camera frames read so far
    private final double[][] looks = new double[Cell.values().length][];   // {height, distance} per cell, last frame only

    /** extra: more processors to feed from the same camera (e.g. a Panels stream). */
    public HiveWebcam(HardwareMap hardwareMap, boolean redAlliance, VisionProcessor... extra) {
        this.redAlliance = redAlliance;
        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, VisionConfig.HIVE_WEBCAM);
        if (webcam == null) {
            portal = null;
            tags = null;
            return;
        }
        tags = new AprilTagProcessor.Builder()
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();
        tags.setDecimation(VisionConfig.HIVE_DECIMATION);
        // The Driver Station "Camera Stream" menu shows this camera with the tags outlined.
        VisionPortal.Builder builder = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(VisionConfig.HIVE_WIDTH, VisionConfig.HIVE_HEIGHT))
                .addProcessor(tags)
                .enableLiveView(false);
        for (VisionProcessor processor : extra) builder.addProcessor(processor);
        portal = builder.build();
    }

    // ----------------------------------------------------------------------------------
    // Which tags belong to which cell (pure maths, no hardware)
    // ----------------------------------------------------------------------------------
    /** Lowest tag ID of a cell (the cell is this ID and the next 3). */
    public static int firstTagId(boolean redAlliance, Cell cell) {
        if (redAlliance) return cell == Cell.SCOREBOARD ? 30 : 34;
        return cell == Cell.AUDIENCE ? 38 : 42;
    }

    public static boolean isCellTag(int id, boolean redAlliance, Cell cell) {
        int first = firstTagId(redAlliance, cell);
        return id >= first && id < first + 4;
    }

    /** The SDK's name for the cell's tag cluster, e.g. "RED SCORING". */
    public static String clusterName(boolean redAlliance, Cell cell) {
        return (redAlliance ? "RED " : "BLUE ") + cell.sdkWord;
    }

    public static Cell other(Cell cell) {
        return cell == Cell.AUDIENCE ? Cell.SCOREBOARD : Cell.AUDIENCE;
    }

    // ----------------------------------------------------------------------------------
    // Reading the camera
    // ----------------------------------------------------------------------------------
    /**
     * Call once per loop. Returns the cell from the newest camera frame, or null if there is
     * no new frame since the last call, the cell isn't in it, or the frame is too old.
     * Each frame is returned only once.
     */
    public Target update(Cell cell) {
        if (portal == null) return null;
        applyCameraSettings();
        List<AprilTagDetection> fresh = tags.getFreshDetections();   // null = no new frame
        if (fresh == null) return null;

        String wantedCluster = clusterName(redAlliance, cell);
        Cell otherCell = other(cell);
        AprilTagClusterDetection cluster = null;
        double rightSum = 0.0, forwardSum = 0.0, upSum = 0.0;
        long frameNanos = 0;
        int singles = 0;
        StringBuilder text = new StringBuilder();
        boolean other = false;

        frames++;
        for (Cell c : Cell.values()) looks[c.ordinal()] = look(fresh, c);
        for (AprilTagDetection detection : fresh) {
            frameNanos = Math.max(frameNanos, detection.frameAcquisitionNanoTime);
            if (detection instanceof AprilTagClusterDetection) {
                // The SDK fitted a pose to the whole cell from the tags it could see.
                AprilTagClusterDetection c = (AprilTagClusterDetection) detection;
                if (c.metadata == null) continue;
                text.append('[').append(c.metadata.shortName).append(' ')
                        .append(c.percentClusterFound).append("%] ");
                if (c.ftcPose == null) continue;
                if (c.metadata.name.equals(wantedCluster)) cluster = c;
                else if (c.metadata.name.equals(clusterName(redAlliance, otherCell))) other = true;
            } else if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection s = (AprilTagSingleDetection) detection;
                text.append(s.id).append(' ');
                if (isCellTag(s.id, redAlliance, otherCell)) other = true;
                if (s.ftcPose == null || !isCellTag(s.id, redAlliance, cell)) continue;
                // The 4 tags sit around the cell, so their average is near its centre.
                rightSum += s.ftcPose.x;
                forwardSum += s.ftcPose.y;
                upSum += s.ftcPose.z;
                singles++;
            }
        }
        seen = text.length() == 0 ? "none" : text.toString().trim();
        otherCellSeen = other;

        double ageMs = (System.nanoTime() - frameNanos) / 1e6;
        if (ageMs < 0.0 || ageMs > MAX_FRAME_AGE_MS) return null;
        if (cluster != null) {
            return target(cluster.ftcPose.x, cluster.ftcPose.y, cluster.ftcPose.z, ageMs,
                    "cell pose (" + cluster.percentClusterFound + "% of tags)");
        }
        if (singles > 0) {
            return target(rightSum / singles, forwardSum / singles, upSum / singles, ageMs,
                    singles + " tag" + (singles == 1 ? "" : "s"));
        }
        return null;
    }

    /** TurretAim takes out TurretConfig.CAMERA_PITCH_DEG; take out the rest here if the tilt was learned instead. */
    private static Target target(double right, double forward, double up, double ageMs, String source) {
        double flip = VisionConfig.HIVE_WEBCAM_UPSIDE_DOWN ? -1 : 1;
        double t = Math.toRadians(tiltDeg() - TurretConfig.CAMERA_PITCH_DEG);
        return new Target(right, forward * Math.cos(t) - flip * up * Math.sin(t),
                up * Math.cos(t) + flip * forward * Math.sin(t), ageMs, source);
    }

    /**
     * {height above the lens, distance along the floor} of one of our cells in this frame, inches, with the camera's
     * tilt taken out. null = not in the frame.
     */
    private double[] look(List<AprilTagDetection> fresh, Cell cell) {
        double up = 0, forward = 0;
        int n = 0;
        for (AprilTagDetection d : fresh) {
            boolean whole = d instanceof AprilTagClusterDetection && ((AprilTagClusterDetection) d).metadata != null
                    && ((AprilTagClusterDetection) d).metadata.name.equals(clusterName(redAlliance, cell));
            boolean single = d instanceof AprilTagSingleDetection && isCellTag(((AprilTagSingleDetection) d).id, redAlliance, cell);
            if (d.ftcPose == null || !(whole || single)) continue;
            if (whole) { up = d.ftcPose.z; forward = d.ftcPose.y; n = 1; break; }
            up += d.ftcPose.z;
            forward += d.ftcPose.y;
            n++;
        }
        if (n == 0) return null;
        up = (VisionConfig.HIVE_WEBCAM_UPSIDE_DOWN ? -up : up) / n;
        forward /= n;
        double tilt = Math.toRadians(tiltDeg());
        return new double[] {up * Math.cos(tilt) + forward * Math.sin(tilt), forward * Math.cos(tilt) - up * Math.sin(tilt)};
    }

    /** The camera's tilt worked out before the match, degrees. Static: the auto teaches the TeleOp. NaN = not yet. */
    private static double learnedTiltDeg = Double.NaN;
    private int tiltFrames, tiltFrame;

    /** TurretConfig.CAMERA_PITCH_DEG if somebody measured it, else what learnTilt() found, else 0. */
    public static double tiltDeg() {
        return TurretConfig.CAMERA_PITCH_DEG != 0 || !tiltKnown() ? TurretConfig.CAMERA_PITCH_DEG : learnedTiltDeg;
    }
    public static boolean tiltKnown() { return TurretConfig.CAMERA_PITCH_DEG != 0 || !Double.isNaN(learnedTiltDeg); }

    /**
     * In INIT, robot standing still on its start spot: the floor distance to the cell is known and the camera measures the
     * straight-line distance, so the cell's height, and from that the camera's tilt, follow. Good to about 5 degrees.
     */
    public void learnTilt(Cell cell, double floorDistanceIn) {
        double[] seen = looks(cell);
        if (seen == null || frames == tiltFrame) return;
        tiltFrame = frames;
        double range = Math.hypot(seen[0], seen[1]);
        if (range <= floorDistanceIn) return;                    // impossible: not standing where we think
        double tilt = tiltDeg() + Math.toDegrees(Math.acos(floorDistanceIn / range) - Math.atan2(seen[0], seen[1]));
        if (tilt < -10 || tilt > 70) return;
        tiltFrames = Math.min(tiltFrames + 1, 50);
        learnedTiltDeg = tiltFrames == 1 ? tilt : learnedTiltDeg + (tilt - learnedTiltDeg) / tiltFrames;
    }

    /** For the Driver Station. */
    public static String tiltText() {
        if (Double.isNaN(learnedTiltDeg)) return tiltKnown() ? "" : ", tilt UNKNOWN (no cell in view)";
        return String.format(java.util.Locale.US, ", tilt about %.0f deg (TurretConfig says %.0f)", learnedTiltDeg, TurretConfig.CAMERA_PITCH_DEG);
    }

    /** How a cell looked in the newest frame: {height, distance} in inches, or null. Used by HiveState. */
    public double[] looks(Cell cell) { return looks[cell.ordinal()]; }
    /** Counts camera frames: unchanged = nothing new to look at. */
    public int frames() { return frames; }

    /** Short exposure stops motion blur. The camera must be streaming before it accepts this. */
    private void applyCameraSettings() {
        if (settingsDone || VisionConfig.HIVE_EXPOSURE_MS <= 0) return;
        if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) return;
        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        GainControl gain = portal.getCameraControl(GainControl.class);
        if (exposure != null) {
            exposure.setMode(ExposureControl.Mode.Manual);
            exposure.setExposure(VisionConfig.HIVE_EXPOSURE_MS, TimeUnit.MILLISECONDS);
        }
        if (gain != null) gain.setGain(VisionConfig.HIVE_GAIN);
        settingsDone = true;
    }

    public boolean present() {
        return portal != null;
    }

    /** Camera state, e.g. STREAMING, or why there is no camera. */
    public String status() {
        return portal == null ? "NOT FOUND (\"" + VisionConfig.HIVE_WEBCAM + "\" in the Robot Configuration)"
                : portal.getCameraState().toString();
    }

    /** Everything the last frame saw: tag IDs and [cells], before our alliance/cell filter. */
    public String tagsSeen() {
        return seen;
    }

    /** True if the last frame saw our hive's OTHER cell (the one we are not scoring on). */
    public boolean otherCellSeen() {
        return otherCellSeen;
    }

    public void close() {
        if (portal != null) portal.close();
    }
}
