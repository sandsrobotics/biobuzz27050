package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.opmodes.auto.MatchRoute.Move;

import java.util.Collections;
import java.util.List;
import java.util.function.DoubleSupplier;

/**
 * Drives a list of Moves with Pedro's follower: it brakes before the end, then HOLDS the end spot.
 * Used by the drive tasks in robot/Tasks. Call follower.update() once per loop first.
 * Each move starts from where the robot really is, so a bump or a late stop doesn't spoil the next one.
 *
 * A move is done when the robot is on the spot and nearly stopped. It also ends if the robot is blocked
 * (a wall, a FLOWER, another robot) or takes too long, so the auto never freezes on a drive.
 */
public final class PathDrive {
    private static final double HEADING_TOLERANCE_DEG = 3.0;
    /** "Nearly stopped": inches and degrees per second. */
    private static final double SETTLED_IN_PER_S = 5.0, SETTLED_DEG_PER_S = 30.0;
    /** Blocked = got less than this far in this long, without being on the spot. (Not speed: a robot pushing on another one jitters.) */
    private static final double BLOCKED_IN = 1.5, BLOCKED_DEG = 5.0, BLOCKED_SECONDS = 0.7;
    private static final double ALREADY_THERE_IN = 0.5;
    /** A passThrough move hands over to the next one this far before its end. */
    private static final double PASS_WITHIN_IN = 10.0;
    private static final double MOVE_TIMEOUT_SECONDS = 6.0;

    private final Follower follower;
    private final boolean blue;
    private final DoubleSupplier clock;      // seconds
    private Pose spot;                       // where the robot should be when the current move ends
    private List<Move> path = Collections.emptyList();
    private int leg;
    private boolean moving;
    private double startedAt, lastMovingAt;
    private Pose movedFrom;                  // where the robot last made real progress

    public PathDrive(Follower follower, boolean blue) {
        this(follower, blue, () -> System.nanoTime() / 1e9);
    }

    PathDrive(Follower follower, boolean blue, DoubleSupplier clock) {
        this.follower = follower;
        this.blue = blue;
        this.clock = clock;
    }

    public void begin(List<Move> moves) {
        path = moves;
        leg = 0;
        beginLeg();
    }

    private void beginLeg() {
        Move move = path.get(leg);
        spot = MovePaths.pose(blue, move.to);
        // Already there: just hold the spot. Pedro CRASHES the OpMode on a path with no length.
        if (follower.pose().distance(spot) < ALREADY_THERE_IN) follower.hold(spot);
        else follower.follow(MovePaths.build(move.startingAt(MovePaths.redFrame(blue, follower.pose())), blue));
        moving = true;
        restartClock();
    }

    /** Call every loop after begin(). True once the move is over; Pedro keeps holding the spot after that. */
    public boolean updateMove() {
        if (!moving) return true;
        if (path.get(leg).passThrough && follower.pose().distance(spot) <= PASS_WITHIN_IN) {
            leg++;
            beginLeg();
            return false;
        }
        boolean onSpot = !follower.following()
                && follower.pose().distance(spot) <= AutoConfig.ARRIVE_TOLERANCE_IN && settledOnHeading();
        if (!onSpot) {
            if (!blocked() && elapsed() < MOVE_TIMEOUT_SECONDS) return false;
            holdHere();                      // don't keep pushing against whatever stopped us
        } else if (leg + 1 < path.size()) {
            leg++;
            beginLeg();
            return false;
        }
        moving = false;
        return true;
    }

    public void stop() {
        follower.stop();
        moving = false;
        spot = null;
    }

    /** How far the robot is from where the last begin() should have taken it, inches. */
    public double missedBy() {
        return path.isEmpty() ? 0 : follower.pose().distance(MovePaths.pose(blue, path.get(path.size() - 1).to));
    }

    public boolean moving() { return moving; }
    /** What the whole route is called: the name of its last move. */
    public String name() { return path.isEmpty() ? "-" : path.get(path.size() - 1).name; }

    private void holdHere() {
        spot = follower.pose();
        follower.hold(spot);
    }

    private double headingErrorDeg() {
        double d = Math.toDegrees(spot.heading() - follower.pose().heading());
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(d)), Math.cos(Math.toRadians(d))));
    }

    private double speed() { return follower.velocity().toVector2D().magnitude(); }
    private double turnRateDeg() { return Math.abs(Math.toDegrees(follower.velocity().omega)); }

    private boolean settledOnHeading() {
        return Math.abs(headingErrorDeg()) <= HEADING_TOLERANCE_DEG
                && speed() <= SETTLED_IN_PER_S && turnRateDeg() <= SETTLED_DEG_PER_S;
    }

    private boolean blocked() {
        Pose now = follower.pose();
        if (now.distance(movedFrom) > BLOCKED_IN || Math.abs(Math.toDegrees(now.heading() - movedFrom.heading())) > BLOCKED_DEG) {
            movedFrom = now;
            lastMovingAt = clock.getAsDouble();
        }
        return clock.getAsDouble() - lastMovingAt >= BLOCKED_SECONDS;
    }

    private void restartClock() {
        startedAt = lastMovingAt = clock.getAsDouble();
        movedFrom = follower.pose();
    }
    private double elapsed() { return clock.getAsDouble() - startedAt; }
}
