# Shooting & Aiming Map: TeleOp vs RPSPredictionDataCollector

Traced from code on master @ 6868412f (2026-12-04). Read-only audit, no code changed.

## 1. Logic map (shared by both OpModes)

```
 Odometry pose (robot centre = wheelbase centre, OUR alliance's own frame, mm / rad)
   │  SharedData.peekOdometryWheelIMUPosition()
   │
   ├──► WHICH CELL?  SharedData.getTargetPoint()          utilities/SharedData.java:65-82
   │      every 4th odometry update (TARGET_CHECK_EVERY_N_LOOPS):
   │        robot y > 1953.4  → Cell A = TARGET_POINT_1 (1479.8, 2153.4)
   │        robot y < 1653.4  → Cell B = TARGET_POINT_2 (1479.8, 1453.4)
   │        1653.4..1953.4    → keep last Cell (deadband ±150 around y = FIELD_MM/2 = 1803.4)
   │        first call / reset → y >= 1803.4 ? A : B
   │
   ├──► PIVOT  Turret.launcherPoint(pose) = pose ⊕ (5.6 mm fwd, 0)   modules/Turret.java:121
   │
   ├──► TURRET  TurretAutoAlign.alignToTarget()            actions/turret/TurretAutoAlign.java:112
   │      fieldAim = atan2(cell − pivot)
   │      turretDeg = wrap(fieldAim − heading + TURRET_OFFSET_DEG)   (SOTM replaces this if SOTMConfig.aimTurret)
   │      clamp to [MIN_TURRET_DEG, MAX_TURRET_DEG] = [-180, +180]  (servo ends ≈ -233 / +195)
   │      servoPos = zeroPos − turretDeg / 1.4881 / 355       (no encoder)
   │      isWithinRange = servo travel-time estimate over && |Δ| < tolerance (2° in both OpModes)
   │
   └──► DISTANCE  ShooterRun.getDistanceToTargetFromCurrentPos(cell)   actions/shooter/ShooterRun.java:314
          = |pivot − cell|, 2-D horizontal only (z / aim height not used)
          (SOTM shotDistance instead only if SOTMConfig.adjustShooterRPS — off)
          │
          ▼
        Shooter.getPrediction(d)                           modules/shooter/Shooter.java:110
          d > 6096 (20 ft) → use 3460
          ShooterInterpolationDataLookup.predict(d): linear interp, d<998 → row 998, d>2251 → row 2251
          rps  = LUT + rpsOffset
          hood = clamp(LUT, 0, 0.5) + hoodOffset
          │
          ▼
        ShooterRun.update()                                ShooterRun.java:98
          shooter.setTargetRPS (clamped ≤ 70) → goToRPS (kF 0.0158·target + kP 0.1425·err, voltage comp ^1)
          hood written = clamp(targetHood + clamp(ΔRPS·0.005, ±0.005), 0, 0.5)   ← RPS-error hood compensation
          ready = |err| < tol for timeToStabilize 50 ms
                 tol: d>2760 0.75 | d>1785 0.75 | else 0.60   (d = -1 in fixed-RPS mode → 0.60)

 SHOT  ShootAllAction (both OpModes)                       actions/shooter/ShootAllAction.java
   start: setShooterRunMode(mode), stopper close, intake stop
   intake start waits on: ShooterReady AND TurretReady; the stopper opens SHOT_PRE_FEED_MS later
       ShooterReady: done when ready, OR after 1000 ms (SHOOTER_READY_TIMEOUT_MS) → FIRES OFF-SPEED
       TurretReady : done when aligned, OR after 3000 ms → FIRES UNALIGNED
   stopper open → intake keeps feeding, turret STOP (held) for shootTimeMS → stopper close + intake stop
   after close: ShooterRun → SHOOT_USING_CURRENT_POINT; turret mode restored
```

## 2. TeleOp vs Collector, side by side

| Step | TeleOp (`decode/TeleOp.java`) | RPSPredictionDataCollector (`test/shooter/...`) |
|---|---|---|
| Cell pick | `SharedData.getTargetPoint()`; pushed to turret/shooter/SOTM only on change (`updateHiveTarget`, :437) | Same call, re-applied to turret every loop (:264-266) |
| Turret mode | `RUN_USING_ODOMETRY` while GP2 X toggle on (default on); STOP at init | Always `RUN_USING_ODOMETRY` |
| Turret tolerance | 2° | 2° (`TURRET_TOLERANCE_DEG`) |
| Turret trim | GP2 dpad L/R **±2°**, A = 0; **never reset at init** | GP1 LT+dpad **±0.5°**; reset to 0 at start and stop |
| Shooter mode during shot | `SHOOT_USING_CURRENT_POINT`: RPS/hood **re-looked-up every loop from live distance** | `SHOOT_USING_TARGET_RPS_HOOD`: RPS/hood **frozen at the LB press** |
| Where RPS/hood come from | LUT(d) + `rpsOffset` / `hoodOffset` | LUT mode (default): LUT(d) + trim, then fixed; manual: free values |
| RPS trim | GP2 dpad up/down ±0.1 → `rpsOffset` (static) | ±0.5 / ±0.1 local trim (not static) |
| Hood trim | GP2 LB+dpad R/L **±0.02** → `hoodOffset` (static) | ±0.002 / ±0.0005 local trim |
| RPS ready tolerance | by distance: 0.60 ≤1785, **0.75** >1785 | always **0.60** (distance = -1 in fixed mode) |
| Intake feed | `IntakeConfig.SHOT_FEED_POWER`, open loop, same at every distance (not in the LUT) | same, LT+Y/X edits it (`SHOT.FEED_POWER`) |
| Hood RPS-compensation | yes (±0.005) | yes (±0.005), same ShooterRun |
| Ready timeouts | fire off-speed after 1 s / unaligned after 3 s | same; ShotLog has `ShooterTimedOut`, **LUTRows / RPSPredictionData do not** |
| Limelight rezero | off (`USE_LIMELIGHT = false`) | never |
| Pass / Cell-down | LB passes if our Cell is confirmed down; GP1 Y = pass (25 RPS / 0.2 hood, placeholders) | none |
| Logged bearing | `hiveBearingDeg(cell, robot centre)` | `hiveBearingDeg(cell, pivot)` (5.6 mm diff, negligible) |

## 3. Aim points

There are **2 shooting aim points** (one per Cell of our Hive) plus 1 dynamic pass point. Neither alliance mirrors anything: both use the same numbers.

| Point | Formula (code) | Value (mm) | Used by |
|---|---|---|---|
| Cell A, `TARGET_POINT_1` | (FIELD/2 − 323.6, FIELD/2 + 350) | **(1479.8, 2153.4)** | robot y > 1953.4 |
| Cell B, `TARGET_POINT_2` | (FIELD/2 − 323.6, FIELD/2 − 350) | **(1479.8, 1453.4)** | robot y < 1653.4 |
| `TARGET_POINT` (DECODE) | = TARGET_POINT_1 | | old decode/ autos only |
| `SOTMConfig.GOALS[0/1]` | {TP1, TP2} | same | SOTM (off) |
| Pass | `FieldConfig.passTarget(robot)` | y = 1000 or 2606.8, x clamped [900, 2706.8] | TeleOp pass only |

FIELD_MM = 142 in = 3606.8 mm, so centre = 1803.4.

Aim-point history (`git log -L`):

| Date / commit | Cell A | Cell B |
|---|---|---|
| 11-20 2be8262a | (2189.8, 1466.8) ← x/y swapped | (1466.8, 1391.9) |
| 11-22 567d7abd | (1466.8, 2189.8) | (1466.8, 1391.9) |
| 11-25 26fcaf62 | (1485, 2189.8) on-field x | (1485, 1391.9) |
| 11-26 01892902 | (1479.8, **2204.1**) c ± 400.7 | (1479.8, **1402.7**) |
| 11-29 17:04 8345e2f9 | (1479.8, **2153.4**) c ± 350 | (1479.8, **1453.4**) |

## 4. Mirrored / derived vs measured

| Quantity | Status | Notes |
|---|---|---|
| RED vs BLUE aim | **Neither mirrored nor flipped: same numbers** | Each alliance has its own frame, 180° rotated (FieldConfig:9-14). Works because there are two Hives, each 323.6 mm toward its own alliance (AprilTagConfig:49), so the rotation maps ours onto theirs. Only the tag IDs differ by alliance. |
| Cell B vs Cell A | **Mirrored** across y = FIELD_MM/2 (±350) | Neither Cell's y was measured on the field. |
| ±350 | Derived; comment is stale | ShooterConfig:17 says 400.7. 350 ≈ 400.7·cos30° = 347.0 (horizontal reach of a raised Cell). No measurement. |
| x = centre − 323.6 | CAD | Manual: 25.5 in / 2 = 323.85 |
| FIELD_MM = 142 in | Team choice | CAD 141.17 in (3585.7), manual ≈ 144. The aim points hang off FIELD_MM/2. With CAD, A would be (1469.3, 2142.9): 10.5 mm in x and y. |
| Old aim pair 2189.8 / 1391.9 | Earlier on-field/CAD numbers | Midpoint 1790.9 (≈ 141 in field), not 1803.4 |
| Cell switch line y = 1803.4, deadband 150 | Derived / TODO-measure | Switches on robot centre y, not line of sight |
| Turret pivot (5.6, 0) | CAD | |
| TurretConfig.SERVO_1_ZERO, SERVO_2_ZERO 0.59 (turret straight ahead) | Found by eye 2026-12-26 (500-2500 us); ends 0.2475 and 0.9325 worked out from it | A constant offset error on every aim. The turret turns about 181 each way and wraps at the back |
| Gear ratio 1.4881 (60:24, 50:84), range 355° | Spec | An error here grows with turret angle |
| Corner zeros (278, 188) / (3315, 193) | Measured | Define the odometry origin |
| Hive footprint, deadzones | Nominal (manual), centred on the field | Path planning only |
| LUT rows | Measured (collector sessions) | See §6 |
| PASS_RPS / PASS_HOOD | Placeholders | |
| Aim height z 1512.2 | Comment only | Not used in any calculation |

## 5. Problems found, ranked by how likely they skew shots

1. **Ready timeouts fire the shot. They don't abort it.** ShooterReady sets done after 1000 ms (`ShooterReady.java:55`), TurretReady after 3000 ms. The ShooterConfig:61 comment ("TeleOp never fires on timeout ... aborts") is false, and `SHOOT_ALL_ACTION_TIMEOUT_MS` is unused. In the collector, the `ShooterTimedOut` flag goes only to ShotLog, **not** to `LUTRows_*.csv` or `RPSPredictionData_*.csv`, so off-speed shots can sit in the LUT source data unmarked.
2. **Unknown whether the LUT rows match the current aim points.** The aim change (±400.7 → ±350) and the big row rewrite landed in the **same commit** (8345e2f9, 11-29 17:04). The row comments still describe the previous rows (1523/0.2855, 1702/0.2785...), the 11-29 11:20/11:50 sessions ran before that commit, and the 2251 row's hood (0.285) predates it. Shooting straight along y, a 50.7 mm aim shift is ~50 mm of distance. On the 1204→1277 segment that is ~0.03 hood and ~1 RPS. Check: the `TargetY` column in pulled ShotLog/RPSPredictionData CSVs (2204.1/1402.7 = old, 2153.4/1453.4 = new). No logs are on this machine.
3. **Hive y-centre error gives opposite-sign errors on the A and B sides.** The Cells mirror about FIELD_MM/2 = 1803.4, which was never measured (CAD says ~1792.9, the old pair 1790.9). If the true centre is off by δ, a robot on the A side reads distance −δ and one on the B side reads +δ, so the hood comes out wrong in opposite directions. That matches the Dec 3 "hood too high on low-Y side, too low on high-Y side" symptom. **A simulated LUT cannot fix this.** Split logged High/Short marks by Cell to test it.
4. **The LUT mixes solution families and is non-monotonic.** Slopes per 100 mm:

   | Segment | ΔRPS | Δhood |
   |---|---|---|
   | 998→1101 | -0.49 | -0.024 |
   | 1101→1204 | -0.49 | **+0.010** (reverses) |
   | 1204→1277 | **+2.05** | **-0.062** (hotspot) |
   | 1277→1326 | 0 | 0 (duplicate row) |
   | 1326→1390 | +0.78 | -0.005 |
   | 1390→1527 | +1.09 | -0.011 |
   | 1527→1705 | +0.56 | -0.004 |
   | 1705→1802 | **-1.03** | -0.005 |
   | 1802→1911 | 0 | 0 (duplicate row) |
   | 1911→2251 | +0.15 | **+0.009** (reverses, old row) |

   At the 1204→1277 hotspot, 30 mm of odometry error is 0.018 hood and 0.6 RPS. Interpolating between two different RPS/hood pairs that each scored can give one that doesn't.
5. **Hood compensation is 5× the tuning resolution.** ShooterRun adds up to +0.005 hood whenever RPS is ≥1 below target, which happens during every feed dip. LUT rows store the *commanded* hood, not the effective one. Both OpModes do this, so it's consistent, but the sim must model it or compare on commanded hood.
6. **Collector and TeleOp gate and shoot differently.**
   - The collector freezes RPS/hood at the LB press and always uses the 0.60 RPS tolerance.
   - TeleOp tracks live distance during the feed and uses 0.75 beyond 1785 mm, so it fires looser than the 1802/1911/2251 rows were collected at.
7. **Static trims leak between runs.** `rpsOffset` and `hoodOffset` are never reset anywhere. `TURRET_OFFSET_DEG` isn't reset at TeleOp init. One TeleOp hood press (0.02) is about 40 fine collector steps and persists until the app restarts. The collector's `LUTRows` output subtracts the offsets; the CSV `LutRPS`/`LutHood` columns include them.
8. **The turret is open-loop.** "Aligned" is a servo travel-time estimate, and the two ZEROs were set by eye. Collector columns `TurretWantDeg` and MissLeft/Right separate a constant zero error from a ratio error (which grows with angle).
9. **Stale comments:**
   - ShooterConfig:17 (400.7)
   - ShooterConfig:61 (abort on timeout)
   - TurretConfig:33 (0.6371 range example)
   - Collector class doc (PushBall/TransferReady, `TELEOP_READY_TIMEOUT_MS`)
   - LUT row comments (describe the replaced rows)

## 6. Before testing a simulated LUT

- **Distance definition:** 2-D horizontal, turret pivot (robot centre + 5.6 mm forward) → (1479.8, 1803.4 ± 350). No height in it.
- **Loading the table:** `shooterData` is copied when `Shooter` is constructed, so Dashboard edits apply only at the next OpMode init.
- **Range:** below 998 mm the first row is used (the launch points at (1524, 609 / 2997.8) are 846 mm away, so they get the 998 row). Above 2251 mm the last row is used.
- **Clear the statics first:** set `rpsOffset = hoodOffset = 0` and `TURRET_OFFSET_DEG = 0` (restart the app or zero them on Dashboard) so the sim table is tested raw.
- **Judging the result:**
  - Expect the sim to disagree most at 1101-1277 and 1705-1911. That's the table's mixed families, not necessarily sim error.
  - Mark shooter timeouts. Discard rows where the ShotLog has `ShooterTimedOut = 1`.
  - Split results by Cell (A vs B) to separate problem 3 (aim-point y) from LUT error.
