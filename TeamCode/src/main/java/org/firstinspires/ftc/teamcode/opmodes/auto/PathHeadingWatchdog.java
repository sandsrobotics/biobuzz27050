package org.firstinspires.ftc.teamcode.opmodes.auto;

/** Detects sustained unintended turns, including rotations that cross the +/-180 degree wrap. */
final class PathHeadingWatchdog {
    private double previousHeadingRadians;
    private double expectedTurnDegrees;
    private double toleranceDegrees;
    private double unwrappedTurnDegrees;
    private double maximumTurnDegrees;
    private double minimumTurnDegrees;

    void reset(double startHeadingRadians, double targetHeadingRadians, double toleranceDegrees) {
        this.previousHeadingRadians = startHeadingRadians;
        this.expectedTurnDegrees = Math.toDegrees(normalize(targetHeadingRadians - startHeadingRadians));
        this.toleranceDegrees = toleranceDegrees;
        this.unwrappedTurnDegrees = 0.0;
        this.maximumTurnDegrees = 0.0;
        this.minimumTurnDegrees = 0.0;
    }

    boolean update(double currentHeadingRadians) {
        unwrappedTurnDegrees += Math.toDegrees(normalize(currentHeadingRadians - previousHeadingRadians));
        previousHeadingRadians = currentHeadingRadians;
        maximumTurnDegrees = Math.max(maximumTurnDegrees, unwrappedTurnDegrees);
        minimumTurnDegrees = Math.min(minimumTurnDegrees, unwrappedTurnDegrees);

        if (expectedTurnDegrees >= 0.0) {
            return maximumTurnDegrees > expectedTurnDegrees + toleranceDegrees
                    || minimumTurnDegrees < -toleranceDegrees;
        }
        return minimumTurnDegrees < expectedTurnDegrees - toleranceDegrees
                || maximumTurnDegrees > toleranceDegrees;
    }

    double getExpectedTurnDegrees() { return expectedTurnDegrees; }
    double getUnwrappedTurnDegrees() { return unwrappedTurnDegrees; }
    double getMaximumTurnDegrees() { return maximumTurnDegrees; }
    double getMinimumTurnDegrees() { return minimumTurnDegrees; }

    private static double normalize(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }
}
