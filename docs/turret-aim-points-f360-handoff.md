# Handoff: Turret aim points per Hive Cell (Fusion 360 agent)

## Your job

Build an **interactive simulation in Fusion 360** (an add-in or script with sliders or drag handles) of our FTC robot
shooting into the BIOBUZZ Hive. Use it to choose **3 turret aim points per Cell** (6 in total). Return them as numbers
we can paste into Java.

- **What the aim points do.** They only control where the **turret points** (side to side). They do not change flywheel
  RPS or hood; those stay on the distance table below.
- **What moves.** Only the aim point's **x** (side to side along the Cell's 20 in width) moves. Its y and height stay
  at the CAD center of the opening.
- **What to maximize.** Side-to-side tolerance at each corner first, up/down second.

## Coordinate frame (all mm, radians in code)

- Field is square, `FIELD_MM = 142 in = 3606.8`. Origin is a field corner; x and y run along the walls.
- Each alliance uses its own frame, so the **numbers are identical for red and blue**. Model red only.
- Hive center: (1803.4, 1803.4). The Hive's pivot axis runs along **x**. Our two Cells sit at **y = 1803.4 ± 400.7**.
- Our Cells are on the low-x half of the Hive: Cell center **x = 1803.4 − 323.6 = 1479.8**. The other alliance's Hive
  half mirrors ours at x = 1803.4 + 323.6.

## Current aim points (the "center" points, from the official BIOBUZZ CAD, 2026-11-26)

| Cell | Aim point (x, y) | Aim height z | Opening faces |
|---|---|---|---|
| A (`TARGET_POINT_1`) | (1479.8, 2204.1) | 1512.2 | +y (out and up) |
| B (`TARGET_POINT_2`) | (1479.8, 1402.7) | 1512.2 | −y (out and up) |

These are exactly the **center of the up Cell's opening face**. I checked this against the geometry below:
545.5·cos30 − 143.6·sin30 = 400.6 from the pivot.

## Hive Cell geometry (please verify against the official CAD and correct anything off)

| Item | Value |
|---|---|
| Pivot height | 1116.3 mm (43.95 in) |
| Up-Cell tilt | 30°: the outer end is raised, so the opening faces outward **and 30° upward**; the face leans back |
| Opening width (along x) | 508 mm (20 in) |
| Opening height (in the face plane) | 356 mm (14 in) |
| Pivot to near end of Cell | 239 mm (9.42 in) |
| Cell depth | 306.5 mm (12.04 in) |
| Hive footprint | 49.46 in (x) × 38.95 in (y), centered on the Hive center |
| Hive legs | 2 in tube at the low-x and high-x ends of the footprint (≈152 mm including lean) |
| Pollen ball | Ø 71.1 mm, 24.9 g (measured) |
| Nectar ball | Ø 91.4 mm, 41.3 g (measured) |

Only the **up** Cell scores. The down Cell and the other Hive half matter only as things a ball could hit.

## Robot and shooter (measure what's missing from the robot CAD)

- The turret pivot is **5.6 mm ahead of the robot center** along the robot heading. The turret aims from that pivot.
- The turret has **no encoder**. It counts as "aligned" once its estimated move time has passed and the error is under
  **±1.5°**. Use ±1.5° (uniform) plus about ±0.5° heading error as the side-to-side error model.
- **Ball exit height above the floor:** UNMEASURED. Get it from the robot CAD (flywheel/hood exit at the turret).
- **Hood servo position → launch angle:** UNMEASURED. Get it from the hood linkage in the robot CAD:
  - Sweep the hood across servo positions 0.27–0.31 (the range we actually use).
  - Servo range is 0.0–0.5 (`MIN_HOOD`/`MAX_HOOD`), and `hoodFlipDirection = true`.
  - Report a table of servo position vs. launch elevation angle.
- **Ball exit speed per flywheel RPS:** UNMEASURED. Calibrate it from the table below:
  - Each row is a shot that went in, so the ball must pass through z = 1512.2 at that row's horizontal distance.
  - Use your CAD hood angle and exit height and solve each row for exit speed.
  - Fit speed = k · RPS. If k isn't roughly constant across rows, report that, because it means the hood map or exit
    height is off.
  - Include quadratic air drag (pollen is a light foam ball). A starting guess is Cd ≈ 0.5 and air density 1.2 kg/m³,
    tuned so all rows fit with one k.

### Shooter distance table (`ShooterInterpolationConfig.shooterData`, tuned on the field 2026-11-28)

The robot interpolates linearly between rows by **flat xy distance from the robot center to the center aim point**,
and clamps outside the table. Shots in recent sessions ran slightly **high**.

| Distance (mm) | Flywheel RPS | Hood servo position | Notes |
|---|---|---|---|
| 993 | 38.00 | 0.3020 | close zone; anything closer uses this row |
| 1218 | 38.88 | 0.2935 | |
| 1340 | 39.30 | 0.2825 | made 20/24 |
| 1394 | 39.48 | 0.2790 | |
| 1540 | 39.50 | 0.2885 | |
| 1702 | 40.50 | 0.2785 | ≈ near corner |
| 2251 | 39.00 | 0.2850 | far corner |

The hood is **not monotonic** with distance (1394 → 1540 goes back up). That is real field data, so keep it. Your
arcs should reproduce it once the hood map and k are right. If a row clearly can't fit, flag it.

## The shooting positions to optimize: the field corners

Robot center positions in the corners. A corner on the low-y side shoots Cell B; one on the high-y side shoots Cell A.
**Bearing** is the angle at the Cell's aim point between the Cell's outward centerline and the line to the robot.
Positive means the robot is at higher x than the Cell.

| Corner | Robot center (x, y) | Cell | Distance | Bearing |
|---|---|---|---|---|
| low-x, low-y (`CORNER_ZERO_POSITION`) | (278, 188) | B | 1709 | −44.7° |
| high-x, low-y (`FAR_CORNER_ZERO_POSITION`) | (3315, 193) | B | 2198 | +56.6° |
| low-x, high-y | (278, 3418.8) | A | 1709 | −44.7° |
| high-x, high-y | (3315, 3413.8) | A | 2198 | +56.6° |

These corners are **the interpolation end points**. Past them, the aim stays at the end point (no extrapolation).

## What we want: 3 aim points per Cell, interpolated by bearing

For each Cell:
- `P_center` = the current CAD aim point (bearing 0°). Keep it fixed unless the sim shows it's wrong.
- `P_lowX` = the aim used at the low-x corner (bearing −44.7°).
- `P_highX` = the aim used at the high-x corner (bearing +56.6°).

On the robot, the aim x is interpolated linearly by bearing between these points (y and z unchanged):

```
b = bearing to the robot, from the Cell's center aim point (deg)
if b <= 0: t = clamp(b / B_LOW, 0, 1);  aimX = centerX + t * (lowX  - centerX)   // B_LOW  = -44.7
else:      t = clamp(b / B_HIGH, 0, 1); aimX = centerX + t * (highX - centerX)   // B_HIGH = +56.6
```

**Direction of the shift.** The aim moves **toward the robot's side**: when the robot is to the right, the aim point
moves slightly right. The reason:
- The up Cell's opening face leans back 30°.
- From a side angle, a ball that arrives high crosses that face later along its path, so it ends up toward the
  **far** edge.
- Shifting the aim toward the robot's side re-centers the ball's vertical spread (and our slight high bias) inside the
  opening's width.

**Expected size of the shift.** Small: probably tens of mm. A rough estimate is about 0.45 × (vertical miss) at 60°.
- Hard limit: keep the ball inside the opening, |aimX − centerX| ≤ 254 − 45.7 (nectar radius) − 30 margin ≈ **178 mm**.
- Check the shift against both ball sizes; pollen is the main one.

### How to pick the values

For each corner:
1. Fire the table shot, using RPS and hood at the distance to the center aim point.
2. Apply the error model: turret ±1.5° and heading ±0.5° side to side; vertical spread from about ±0.002 hood servo
   and ±0.5 RPS. Also try a +0.002 hood bias toward "high", because shots run slightly high.
3. Sweep aimX along the opening width. For each value, record the side-to-side hit window: the range of turret angle
   error that still scores (the ball fully crosses the opening face inside its edges without touching them).
4. Pick the aimX that **maximizes the smaller side of that window**, then check that the up/down window isn't hurt.

## Interactive simulation (requirements)

- **Field:** the Hive with both halves, the up and down Cells at 30° tilt, and the legs. Use the real CAD bodies where
  you have them.
- **Robot:** draggable or slider-driven position (x, y). The turret points from its pivot at the interpolated aim
  point.
- **Live readouts:** distance, bearing, the RPS/hood the table gives, interpolated aimX, and the side-to-side and
  up/down hit windows (mm and degrees).
- **Trajectories:** the 3D trajectory from exit height using the hood angle and k·RPS (with drag), plus a fan of
  trajectories for the error model, colored by in or out.
- **Editing:** editable `P_lowX` / `P_highX` per Cell (sliders), so we can see the hit % change live.
- **Toggles:** pollen vs nectar; Cell A vs B.

## Deliverables back to us

1. The 6 aim points as Java (keep the center points at the CAD values unless you found them wrong):
   ```java
   // Cell A (TARGET_POINT_1)
   public static double AIM_A_LOW_X_MM = ...;   // used at bearing -44.7 deg (low-x corner)
   public static double AIM_A_HIGH_X_MM = ...;  // used at bearing +56.6 deg (high-x corner)
   // Cell B (TARGET_POINT_2)
   public static double AIM_B_LOW_X_MM = ...;
   public static double AIM_B_HIGH_X_MM = ...;
   ```
   (y stays 2204.1 for A and 1402.7 for B.)
2. Hit window at each corner, center aim vs. shifted aim (side-to-side ± degrees, up/down ± mm).
3. The measured **hood servo → launch angle** table, **exit height**, and fitted **k (m/s per RPS)**, plus any table
   rows that didn't fit.
4. Any CAD values above that were wrong (Cell size, tilt, aim point, Hive frame near the opening edges).

## For the robot-code agent afterwards (not your job)

The shift goes in `TurretAutoAlign.alignToTarget()`, applied only when the target is a Hive Cell (passes and SOTM
untouched). Shooter distance/RPS/hood keep using the center point. Add a unit test in `TurretAutoAlignTest` covering:
0° gives the center, the corners give the end points, the clamp past the corners, and A vs B.
