package org.firstinspires.ftc.teamcode.opmodes.auto.route;

import static org.firstinspires.ftc.teamcode.opmodes.auto.route.Leg.curve;
import static org.firstinspires.ftc.teamcode.opmodes.auto.route.Leg.curveFacing;
import static org.firstinspires.ftc.teamcode.opmodes.auto.route.Leg.line;
import static org.firstinspires.ftc.teamcode.opmodes.auto.route.Leg.lineFacing;
import static org.firstinspires.ftc.teamcode.opmodes.auto.route.Mech.FEED;
import static org.firstinspires.ftc.teamcode.opmodes.auto.route.Mech.INTAKE;
import static org.firstinspires.ftc.teamcode.opmodes.auto.route.Mech.LAUNCH;
import static org.firstinspires.ftc.teamcode.opmodes.auto.route.Mech.NONE;
import static org.firstinspires.ftc.teamcode.opmodes.auto.route.Mech.PLACE;

/**
 * THE BIOBUZZ AUTONOMOUS ROUTE. This is the file to edit to change what the robot does.
 *
 * Everything is written in RED coordinates (inches, degrees, field is 144 x 144, +x right, +y up).
 * Blue is generated automatically by rotating the whole route 180 degrees about the field center.
 * The same geometry is in paths/BioBuzz_Red_Auto.pp for the Pedro visualizer.
 *
 * How to read it: a route is a list of BLOCKS; a block is a list of STEPS.
 *   drive(name, mechanisms, handoff, legs...)  drive the legs as one smooth path
 *   pause(name, seconds, mechanisms)            stand still while mechanisms run
 *
 * Leg types (the robot's nose does what the name says):
 *   line / curve                 heading turns steadily to the leg's heading while driving
 *   lineFacing / curveFacing     heading stays at the leg's heading the whole way
 *
 * Handoff: how many inches from the end of a drive the NEXT step may begin. Use STOP (0) to wait
 * until the robot has fully stopped; use 1 to 2 when the next step is just a pause, so the robot
 * does not waste time creeping the last inch.
 *
 * Before each block the time guard checks that the block and the drive to the park spot still fit
 * in the 30 s auto. If not, the remaining blocks are skipped and the robot parks. Blocks are in
 * priority order, so the LAST ones are the ones that get dropped first.
 */
public final class BioBuzzRoute {
    private BioBuzzRoute() { }

    // Start pose (red). Telemetry shows the pose to place the robot at; blue is mirrored.
    public static final double START_X = 59.25;
    public static final double START_Y = 14.0;
    public static final double START_HEADING_DEG = 90.0;

    // Mechanism run times (seconds). Trim these first if the time guard is skipping blocks.
    private static final double PRELOAD_SHOT_SECONDS = 3.0;
    private static final double GARDEN_DWELL_SECONDS = 2.0;
    private static final double HIVE_SHOT_SECONDS = 1.5;
    private static final double LOADING_WAIT_SECONDS = 1.0;
    private static final double FLOWER_PLACEMENT_SECONDS = 0.75;
    private static final double POLLEN_PICKUP_SECONDS = 1.0;

    // Garden sweep line. The .pp used 9 (robot edge exactly on the wall); 10 leaves 1 in of margin.
    private static final double GARDEN_Y = 10.0;

    private static final double STOP = 0.0;

    public static Route build() {
        return Route.builder(START_X, START_Y, START_HEADING_DEG)

                // 1. Preload, shot from the start pose. The launcher is cold, so feeding waits for
                //    spin-up (RobotConfig.AUTO_SHOOTER_SPINUP_SECONDS).
                .block("Preload")
                .pause("Preload shot", PRELOAD_SHOT_SECONDS, LAUNCH | FEED)

                // 2. Garden. Hop up 6 in while turning 90 -> 180 (clear of the wall) and STOP so the
                //    turn is finished, then curve down onto the wall line and sweep it straight.
                .block("Garden")
                .drive("Garden entry", INTAKE, STOP,
                        line(59.25, 20, 180))
                .drive("Garden sweep", INTAKE, 2.0,
                        curveFacing(59.25, GARDEN_Y, 50.25, GARDEN_Y, 180),
                        lineFacing(11.5, GARDEN_Y, 180))
                .pause("Garden dwell", GARDEN_DWELL_SECONDS, INTAKE)

                // 3. Far Hive. Short approach, then one long curve while the heading turns 180 -> 270.
                //    The launcher pre-spins on the way so the shot starts the moment we arrive.
                .block("Far Hive")
                .drive("Far Hive", LAUNCH, 1.0,
                        lineFacing(20, 14, 180),
                        curve(20, 126, 59.25, 126, 270))
                .pause("Far Hive shot", HIVE_SHOT_SECONDS, LAUNCH | FEED)

                // 4. Loading Zone.
                .block("Loading Zone")
                .drive("Loading Zone", INTAKE, 2.0,
                        curve(20, 126, 18, 108, 180))
                .pause("Loading wait", LOADING_WAIT_SECONDS, INTAKE)

                // 5. Left flower: three legs chained, no stops between them.
                .block("Left flower")
                .drive("Left flower", NONE, 2.0,
                        line(20, 108, 270),
                        lineFacing(20, 48, 270),
                        line(18, 48, 180))
                .pause("Left flower placement", FLOWER_PLACEMENT_SECONDS, PLACE)
                .pause("Left pollen pickup", POLLEN_PICKUP_SECONDS, INTAKE)

                // 6. Rear flower: turn 180 -> 90 over the first 2 in, then the open curve at heading 90.
                .block("Rear flower")
                .drive("Rear flower", NONE, 2.0,
                        line(20, 48, 90),
                        curveFacing(20, 126, 48, 126, 90))
                .pause("Rear flower placement", FLOWER_PLACEMENT_SECONDS, PLACE)
                .pause("Rear pollen pickup", POLLEN_PICKUP_SECONDS, INTAKE)

                // 7. Near Hive: one smooth arc out of the corner, then the long curve to the Hive.
                //    The corner arc ends at heading 269, not 270, so the ~180 degree turn has one
                //    definite direction (270 is exactly opposite 90 and could spin either way).
                .block("Near Hive")
                .drive("Near Hive", LAUNCH, 1.0,
                        curve(20, 126, 20, 112, 269),
                        curve(20, 14, 59.25, 18, 90))
                .pause("Near Hive shot", HIVE_SHOT_SECONDS, LAUNCH | FEED)

                // Parking is automatic (ParkPlanner): it always runs last, and picks its path from
                // where the robot actually is, so it also works after an early bail-out.
                .build();
    }
}
