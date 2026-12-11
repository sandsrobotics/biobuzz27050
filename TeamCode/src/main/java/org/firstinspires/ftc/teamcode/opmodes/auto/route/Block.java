package org.firstinspires.ftc.teamcode.opmodes.auto.route;

import java.util.Collections;
import java.util.List;

/**
 * A group of steps that are run together or skipped together (for example "drive to the Far Hive,
 * then shoot"). Before starting a block the time guard checks that the block AND the drive to the
 * park spot still fit in the auto; if not, the rest of the route is skipped and the robot parks.
 */
public final class Block {
    public final String name;
    public final List<Step> steps;
    /** Sum of the steps' planned durations. */
    public final double estimateSeconds;
    /** Where the robot is when the block finishes (red frame). */
    public final double endX, endY;

    Block(String name, List<Step> steps) {
        this.name = name;
        this.steps = Collections.unmodifiableList(steps);
        double total = 0.0;
        for (Step step : steps) total += step.estimateSeconds;
        this.estimateSeconds = total;
        Step last = steps.get(steps.size() - 1);
        this.endX = last.endX;
        this.endY = last.endY;
    }
}
