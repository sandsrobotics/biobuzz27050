package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.config.FieldConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute.Move;
import org.firstinspires.ftc.teamcode.opmodes.auto.MovePaths;
import org.firstinspires.ftc.teamcode.opmodes.auto.PathDrive;

import java.util.List;

/**
 * HOLD A BUTTON TO DRIVE SOMEWHERE, LET GO TO STOP. Shared by TELEOP and VKTelOp.
 *   SHOOT .. (VKTelOp only) the spot beside the hive, in line with the cell that is UP
 *   FRONT .. straight in front of the cell that is UP, facing it, round the hive if needed
 *   PARK ... the loading zone
 * If the hive tips on the way, SHOOT and FRONT go on to the other cell. Other robots are not seen: if one is in the way the
 * robot stops pushing, rumbles long and says BLOCKED. Let go, drive around it, and hold the button again.
 */
final class HeldDrives {
    enum Spot { NONE, SHOOT, FRONT, PARK }

    /** A drive that ends further than this from its spot was blocked. */
    private static final double BLOCKED_IN = 4.0;
    /** What the turret comfortably reaches from the SHOOT spot, degrees left / right of straight ahead. */
    private static final double REACH_LEFT_DEG = 50, REACH_RIGHT_DEG = 75;

    private final PathDrive pathDrive;
    private final Follower follower;
    private final Controls controls;
    private final boolean blue;
    private Spot drivingTo = Spot.NONE;
    private boolean arrived, drivingToFar;       // drivingToFar = the cell this drive is for
    private String status = "driving";

    HeldDrives(Follower follower, boolean blue, Controls controls) {
        this.follower = follower;
        this.blue = blue;
        this.controls = controls;
        pathDrive = new PathDrive(follower, blue);
    }

    /** True while a button has the robot: the sticks must not drive. */
    boolean active() { return drivingTo != Spot.NONE; }
    /** For the Driver Station; only meaningful while active(). */
    String status() { return status; }

    /**
     * Every loop. farUp = which cell is up; stayPut = a burst is running, don't leave because the hive tipped;
     * turretAims = false makes the whole robot face the cell at the SHOOT spot.
     */
    void update(boolean shoot, boolean front, boolean park, boolean farUp, boolean stayPut, boolean turretAims) {
        Spot held = held(shoot, front, park);
        boolean toCell = held == Spot.SHOOT || held == Spot.FRONT;
        if (held != drivingTo || toCell && drivingToFar != farUp && !stayPut) {   // new button, or the hive tipped on the way
            if (active()) pathDrive.stop();
            drivingTo = held;
            drivingToFar = farUp;
            arrived = false;
            double[] at = MovePaths.redFrame(blue, follower.pose());
            if (held == Spot.SHOOT) begin(MatchRoute.toShootingSpot(at, besideHive(at, farUp, turretAims)));
            else if (held == Spot.FRONT) begin(MatchRoute.toFront(at, farUp));
            else if (held == Spot.PARK) begin(MatchRoute.toPark(at));
        }
        if (active() && !arrived && pathDrive.updateMove()) {      // Pedro keeps holding the spot after this
            arrived = true;
            boolean blocked = pathDrive.missedBy() > BLOCKED_IN;
            controls.rumble(blocked ? 800 : 200);
            status = blocked ? "BLOCKED: LET GO, drive around it, then hold again"
                    : "holding: " + pathDrive.targetLabel() + " (let go to drive)";
        }
    }

    /** A drive already running keeps going until ITS button is released. */
    private Spot held(boolean shoot, boolean front, boolean park) {
        if (drivingTo == Spot.SHOOT && shoot || drivingTo == Spot.FRONT && front || drivingTo == Spot.PARK && park) return drivingTo;
        return shoot ? Spot.SHOOT : front ? Spot.FRONT : park ? Spot.PARK : Spot.NONE;
    }

    private void begin(List<Move> path) {
        pathDrive.begin(path);
        status = "driving to: " + path.get(path.size() - 1).name + " (let go to stop)";
    }

    /** MID_SPOT's distance from the hive, in line with the cell. Keeps the heading if the turret reaches the cell from there. */
    private static double[] besideHive(double[] at, boolean farUp, boolean turretAims) {
        double[] cell = FieldConfig.cell(false, farUp);            // red frame, like the paths
        double x = FieldConfig.MID_SPOT[0], y = cell[1];
        double toCell = Math.toDegrees(Math.atan2(cell[1] - y, cell[0] - x));
        double right = turretAims ? wrap(at[2] - toCell) : 0;      // how far right of straight ahead the cell would be
        return new double[] {x, y, toCell + Math.max(-REACH_LEFT_DEG, Math.min(REACH_RIGHT_DEG, right))};
    }

    private static double wrap(double deg) { return ((deg % 360) + 540) % 360 - 180; }
}
