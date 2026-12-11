package org.firstinspires.ftc.teamcode.opmodes.auto.route;

import java.util.Locale;

/**
 * Decides, from the clock, whether there is still time for another block or whether the robot
 * must go park NOW. All positions are RED coordinates. Pure math, no robot objects.
 */
public final class TimeGuard {
    /** Spare time required beyond the estimate before a new block is started. */
    private static final double START_MARGIN_SECONDS = 0.8;
    /** Spare time required beyond the park estimate before a running step is abandoned. */
    private static final double BAILOUT_MARGIN_SECONDS = 0.4;

    private final double limitSeconds;

    public TimeGuard(double limitSeconds) {
        this.limitSeconds = limitSeconds;
    }

    /** True if {@code block} and the drive to park afterwards still fit before the limit. */
    public boolean blockFits(double nowSeconds, Block block) {
        return nowSeconds + block.estimateSeconds + ParkPlanner.estimateSeconds(block.endX, block.endY)
                + START_MARGIN_SECONDS <= limitSeconds;
    }

    /** True if the robot, at (redX, redY), must stop what it is doing and park right now. */
    public boolean mustBailOut(double nowSeconds, double redX, double redY) {
        return nowSeconds + ParkPlanner.estimateSeconds(redX, redY) + BAILOUT_MARGIN_SECONDS
                >= limitSeconds;
    }

    /** One-line prediction of what will run and what will be skipped, shown during init. */
    public String summarize(Route route) {
        StringBuilder run = new StringBuilder();
        StringBuilder skip = new StringBuilder();
        double t = 0.0;
        double x = route.startX;
        double y = route.startY;
        boolean cut = false;
        for (int i = 0; i < route.blocks.size(); i++) {
            Block block = route.blocks.get(i);
            boolean fits = !cut && (i == 0 || blockFits(t, block));
            if (fits) {
                t += block.estimateSeconds;
                x = block.endX;
                y = block.endY;
                if (run.length() > 0) run.append(", ");
                run.append(block.name);
            } else {
                cut = true;
                if (skip.length() > 0) skip.append(", ");
                skip.append(block.name);
            }
        }
        t += ParkPlanner.estimateSeconds(x, y);
        return String.format(Locale.US, "est finish %.1f s | runs: %s | skips: %s | then park",
                t, run, skip.length() == 0 ? "nothing" : skip.toString());
    }
}
