package org.firstinspires.ftc.teamcode.robot;

/**
 * What the autonomous leaves behind for TeleOp (static fields survive between OpModes while the
 * Robot Controller app stays running). TeleOp checks {@code valid} and how old it is, and falls back
 * to its own start-pose choice if it looks stale (e.g. the app was restarted).
 */
public final class MatchState {
    private MatchState() { }

    public static boolean valid;
    public static boolean blue;
    public static double x, y, headingRadians;
    /** Which cell is up after our last auto shot: true = the alliance's FAR cell. */
    public static boolean farCellUp;
    public static int tipsEstimated;
    public static long savedAtMs;

    public static void save(boolean blueAlliance, double px, double py, double heading,
                            boolean farUp, int tips) {
        valid = true; blue = blueAlliance; x = px; y = py; headingRadians = heading;
        farCellUp = farUp; tipsEstimated = tips; savedAtMs = System.currentTimeMillis();
    }

    /** True if the saved pose is recent enough to trust (default: within 10 minutes). */
    public static boolean fresh(long maxAgeMs) {
        return valid && System.currentTimeMillis() - savedAtMs <= maxAgeMs;
    }

    public static void clear() { valid = false; }
}
