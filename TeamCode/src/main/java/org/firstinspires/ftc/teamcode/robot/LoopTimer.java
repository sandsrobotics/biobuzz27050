package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Where the loop time goes. Call start() at the top of the loop, mark(SECTION) after each part, end() at the
 * bottom. Shows the average and worst time of each part over the last second, and the whole loop (top to
 * top, so it includes what the SDK does between loops, like sending telemetry).
 */
public final class LoopTimer {
    private static final double WINDOW_S = 1.0;

    private final String[] names;
    private final long[] sumNs, maxNs;
    private long lastNs, loopStartNs, loopSumNs, loopMaxNs, windowStartNs;
    private int loops;
    private String report = "measuring...";

    public LoopTimer(String... names) {
        this.names = names;
        sumNs = new long[names.length];
        maxNs = new long[names.length];
    }

    /** Top of the loop. */
    public void start() {
        long now = System.nanoTime();
        if (loopStartNs != 0) {
            long loop = now - loopStartNs;
            loopSumNs += loop;
            loopMaxNs = Math.max(loopMaxNs, loop);
            loops++;
        } else {
            windowStartNs = now;
        }
        loopStartNs = now;
        lastNs = now;
        if (now - windowStartNs >= WINDOW_S * 1e9 && loops > 0) summarize(now);
    }

    /** The part with this index just finished. */
    public void mark(int section) {
        if (loopStartNs == 0) return;   // not started yet (e.g. Robot.update() during INIT)
        long now = System.nanoTime();
        long t = now - lastNs;
        sumNs[section] += t;
        if (t > maxNs[section]) maxNs[section] = t;
        lastNs = now;
    }

    private void summarize(long now) {
        StringBuilder s = new StringBuilder(String.format("LOOP avg %.1f ms, worst %.1f ms (%d loops/s)",
                loopSumNs / 1e6 / loops, loopMaxNs / 1e6, Math.round(loops / ((now - windowStartNs) / 1e9))));
        for (int i = 0; i < names.length; i++) {
            s.append(String.format("\n  %-16s avg %4.1f  worst %4.1f", names[i], sumNs[i] / 1e6 / loops, maxNs[i] / 1e6));
            sumNs[i] = 0;
            maxNs[i] = 0;
        }
        report = s.toString();
        loopSumNs = 0;
        loopMaxNs = 0;
        loops = 0;
        windowStartNs = now;
    }

    public void show(Telemetry telemetry) { telemetry.addLine(report); }
}
