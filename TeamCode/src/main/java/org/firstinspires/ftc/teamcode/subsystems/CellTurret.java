package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.vision.HiveWebcam;

/**
 * TURRET AIMING FOR THE AUTO: the same Turret, TurretAim maths and webcam as VKTelOp, without the buttons.
 * It points at the cell's spot from the field map, and at the camera's spot once the webcam has seen the tags.
 * A camera spot far from the map is not believed (wrong mount numbers must not throw a shot away).
 *
 * START WITH THE TURRET POINTING STRAIGHT AHEAD. It only moves after START.
 */
public final class CellTurret {
    /** The camera may move the aim spot at most this far (inches) from the field map. */
    private static final double MAX_CAMERA_SHIFT_IN = 8.0;
    /** When the chassis has to help, bring the cell this far (degrees) inside the turret's limits. */
    private static final double REACH_MARGIN_DEG = 5.0;

    /** Stay this far (degrees) away from the end of the servos' travel. */
    private static final double SERVO_END_MARGIN_DEG = 2.0;

    private final boolean blue;
    private final double min, max;           // never leaves the range where both servos hold the turret
    private final Turret turret;
    private final HiveWebcam webcam;
    private final TurretAim map = new TurretAim(), camera = new TurretAim();
    private boolean far, seeded;
    /** false = ignore the AprilTags and aim from the field map only. */
    public boolean useCamera = true;

    public CellTurret(HardwareMap hardwareMap, boolean blue) {
        this.blue = blue;
        turret = new Turret(hardwareMap);
        min = minReach() + SERVO_END_MARGIN_DEG;
        max = maxReach() - SERVO_END_MARGIN_DEG;
        webcam = new HiveWebcam(hardwareMap, !blue);
    }

    public boolean present() { return turret.present(); }

    /** Call when START is pressed. */
    public void start() { turret.resetClock(); }

    /** Every loop. straight = point straight ahead (preload shot, parking) instead of at the cell. */
    public void update(double nowMs, Pose p, boolean farCell, boolean straight) {
        if (!seeded || farCell != far) {
            far = farCell;
            seeded = true;
            double[] cell = FieldConfig.cell(blue, far);
            map.seed(cell[0], cell[1]);
            camera.seed(cell[0], cell[1]);
        }
        HiveWebcam.Target frame = webcam.update(
                FieldConfig.isRear(blue, far) ? HiveWebcam.Cell.SCOREBOARD : HiveWebcam.Cell.AUDIENCE);
        double heading = Math.toDegrees(p.heading());
        map.update(nowMs, p.x(), p.y(), heading, turret.angle(), turret.target(), null);
        camera.update(nowMs, p.x(), p.y(), heading, turret.angle(), turret.target(), frame);
        turret.setTarget(straight ? 0.0 : Range.clip(wanted(), min, max));
        turret.update();
    }

    /** The turret has arrived where it should point; false while the cell is out of its reach. */
    public boolean onTarget(boolean straight) {
        double want = straight ? 0.0 : wanted();
        return Math.abs(want - turret.angle()) < TurretConfig.SHOOT_TOLERANCE_DEG;
    }

    /** Degrees the CHASSIS must turn (+ = left) so the turret can reach the cell; 0 when it already can. */
    public double chassisTurnNeeded() {
        double want = wanted();
        if (want >= min && want <= max) return 0.0;
        // Chassis left (+) moves the cell to the right in the turret's view: go to the nearer end.
        double toMax = wrap(max - REACH_MARGIN_DEG - want), toMin = wrap(min + REACH_MARGIN_DEG - want);
        return Math.abs(toMax) < Math.abs(toMin) ? toMax : toMin;
    }

    public String summary() {
        return String.format(java.util.Locale.US, "%.0f deg, target %.0f (%s)", turret.angle(), turret.target(),
                usingCamera() ? "camera" : camera.cameraConfirmed() ? "field map: camera spot is too far off" : "field map");
    }

    public HiveWebcam webcam() { return webcam; }
    /** Before START: keeps the camera picture fresh without moving the turret. */
    public void lookOnly() { webcam.update(HiveWebcam.Cell.AUDIENCE); }
    /** Can the turret point this far to the right (degrees) with both servos holding it? */
    public boolean reaches(double degreesRight) { return degreesRight >= min && degreesRight <= max; }
    public String cameraStatus() { return webcam.status() + ", tags seen: " + webcam.tagsSeen(); }

    public void close() { webcam.close(); }

    private boolean usingCamera() {
        return useCamera && camera.cameraConfirmed()
                && Math.hypot(camera.cellX() - map.cellX(), camera.cellY() - map.cellY()) <= MAX_CAMERA_SHIFT_IN;
    }

    /**
     * The angles where BOTH servos can still hold the turret (degrees, + = right), inside MIN_DEG..MAX_DEG.
     * Past these one servo runs out of travel and goes limp, and further out both do.
     */
    private static double minReach() { return Math.max(TurretConfig.MIN_DEG, Math.max(end(TurretConfig.RIGHT_CENTER, false, -1), end(TurretConfig.LEFT_CENTER, TurretConfig.LEFT_OPPOSITE, -1))); }
    private static double maxReach() { return Math.min(TurretConfig.MAX_DEG, Math.min(end(TurretConfig.RIGHT_CENTER, false, 1), end(TurretConfig.LEFT_CENTER, TurretConfig.LEFT_OPPOSITE, 1))); }

    /** Turret angle at which a servo with this center reaches the end of its travel, turning left (-1) or right (+1). */
    private static double end(double center, boolean opposite, int direction) {
        boolean positionRises = (direction > 0) != (TurretConfig.REVERSED != opposite);
        double travel = positionRises ? 1.0 - center : center;
        return direction * travel * TurretConfig.SERVO_RANGE_DEG / TurretConfig.GEAR_RATIO;
    }

    private static double wrap(double deg) { return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(deg)), Math.cos(Math.toRadians(deg)))); }

    private double wanted() { return (usingCamera() ? camera : map).turretTarget(); }
}