# BIOBUZZ autonomous route coordinates

These coordinates mirror `auto/route/BioBuzzRoute.java` (field size 144 × 144 in). Positions are inches; headings are degrees. The red route is defined in `BioBuzzRoute` and the blue route is its 180° field rotation: `(x, y, heading) → (144 − x, 144 − y, heading + 180°)`.

## Red route

| Order | Step | End pose / route | Mechanism |
|---|---|---|---|
| 1 | Start and preload | `(59.25, 14, 90°)` | Launcher and feeder run for 3 s. |
| 2 | Garden entry | `(59.25, 20, 180°)` | Intake runs. |
| 3 | Garden sweep | Quadratic curve via `(59.25, 10)` to `(50.25, 10)`, then straight to `(11.5, 10)`; heading 180°. | Intake runs during drive and 2 s dwell. |
| 4 | Far Hive | Straight to `(20, 14)` at 180°, then curve via `(20, 126)` to `(59.25, 126, 270°)`. | Launcher pre-spins during drive; launcher and feeder run for 1.5 s at the end. |
| 5 | Loading Zone | Curve via `(20, 126)` to `(18, 108, 180°)`. | Intake runs during drive and 1 s wait. |
| 6 | Left flower | `(20,108,270°)` → `(20,48,270°)` → `(18,48,180°)`. | Placement wait 0.75 s, then intake for 1 s. |
| 7 | Rear flower | `(20,48,90°)`, then curve via `(20,126)` to `(48,126,90°)`. | Placement wait 0.75 s, then intake for 1 s. |
| 8 | Near Hive | Curve via `(20,126)` to `(20,112,269°)`, then curve via `(20,14)` to `(59.25,18,90°)`. | Launcher pre-spins during drive; launcher and feeder run for 1.5 s at the end. |
| 9 | Park | Normally curve via `(20,14)` to `(18,108,180°)`. | Motors stop. If the route is skipped or bailed out early, `ParkPlanner` chooses a park path from the robot's current pose. |

The first route start is `(59.25,14,90°)`, not the wall start used by the earlier three-waypoint auto. Place the robot at the start pose shown in the autonomous telemetry. Blue coordinates are mirrored from this route; its start is `(84.75,130,270°)`.

## Route behavior

The auto checks whether each optional block and the drive to park fit inside the 29 s limit. If not, it skips the remaining blocks and parks. It also bails out to a park path if the run falls behind. The `.pp` files show the nominal geometry; the dynamic early-park alternatives are selected at runtime.

Coordinates and preview geometry document the software plan; they do not confirm field clearance or mechanism performance. Verify the start pose, field axes, and route at low speed on the actual field.
