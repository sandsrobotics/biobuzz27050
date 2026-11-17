# BIOBUZZ autonomous route coordinates

These are the exact coordinates currently configured in the Blue and Red autonomous files and Pedro route previews. Positions are inches; headings are degrees. Each pose is `(x, y, heading)`.

## Blue

| Order | Waypoint | Pose `(x, y, heading)` | Purpose |
|---|---|---:|---|
| 1 | Start | `(135, 72, 180°)` | Robot center 9 in from the blue wall, centered on the Y=72 midline, front facing inward toward decreasing X. |
| 2 | Pickup approach | `(120, 96, 180°)` | Approach the blue Flower/POLLEN pickup. Keep the robot facing 180°. |
| 3 | HIVE shooting standoff | `(84.75, 126, 270°)` | Stop about 55.5 in from field center `(72,72)`; face toward decreasing Y. |

Segments: start → pickup, then pickup → HIVE standoff. The second segment changes heading from 180° to 270°.

## Red

| Order | Waypoint | Pose `(x, y, heading)` | Purpose |
|---|---|---:|---|
| 1 | Start | `(9, 72, 0°)` | Robot center 9 in from the red wall, centered on the Y=72 midline, front facing inward toward increasing X. |
| 2 | Pickup approach | `(24, 48, 0°)` | Approach the red Flower/POLLEN pickup. Keep the robot facing 0°. |
| 3 | HIVE shooting standoff | `(59.25, 18, 90°)` | Stop about 55.5 in from field center `(72,72)`; face toward increasing Y. |

Segments: start → pickup, then pickup → HIVE standoff. The second segment changes heading from 0° to 90°.

## Mechanism timing currently configured

1. Drive from start to pickup with both intake motors on.
2. Collect at the pickup waypoint for the selected dwell (default 1 second).
3. Drive from pickup to the HIVE standoff with both launcher motors spinning.
4. Spin up at the standoff for 1 second.
5. Feed/shoot for 5 seconds with both launcher motors and both intake motors running.
6. Stop at the HIVE standoff after feeding.

## Important field check

This records the software's current coordinates; it does not prove the robot is physically placed at those coordinates or that the pickup/standoff points match the real field. Confirm the field origin, axis directions, robot center, and heading with the robot on the actual field before using these poses as a new autonomous baseline.
