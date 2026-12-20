# OctoQuad odometry drift: back-to-basics investigation (2026-12-19)

Goal: under 50 mm x/y error, and under 1 degree of heading error, after 2:30 of auto plus TeleOp. The stretch goal is under 2 in.

Evidence used:
- the code at master `862aafee`;
- the logs already on disk: `robot-logs/run-20261211-215034-auto-teleop.log`, `robot-logs/logcat-20261211-185419.log` and `robot-logs/pull-20261211-*`;
- the FTC SDK 11.0.0 OctoQuad driver source.

The robot was offline (no adb), so the build that ran is **unknown**. Since Dec 11, only `02a48176` changed the odometry path; it set the Limelight rezero heading.

## 1. Which constants can actually cause drift?

The MK2 board integrates its own pose from one X pod, one Y pod and its IMU. That decides which measured numbers matter:

| Constant | Reaches the pose? | Drift it can cause |
|---|---|---|
| `COUNTS_PER_MM_X` / `_Y` | yes | Scale error. It is proportional to distance from the last zero, so out-and-back cancels. 0.5% over 3.6 m is 18 mm. |
| `IMU_HEADING_SCALAR` | yes | Heading error, proportional to the net rotation. **Each 1° of heading error is 17 mm of x/y error per metre driven.** |
| `INVERT_*`, `MIRROR_BOARD_FRAME` | yes | Gross, obvious errors (driving backwards, mirrored curves). |
| `TCP_OFFSET_MM_X` / `_Y` | yes | **No cumulative drift.** The offset only picks which rigid point the pose describes. The SDK javadoc says so, and so does the kinematics: an X pod's speed depends only on its lateral position and a Y pod's only on its fore/aft position, so any pair of offsets tracks some fixed point. A wrong value gives a body-fixed offset (up to ~30 mm here), not drift. |
| `TRACK_WIDTH_MM`, `COUNTS_PER_MM_X2` | **no** | **None.** Only `monitorHeadingDeg()` reads them, and no match code or log ever records that monitor. |

So most of the repeated calibration effort went into track width and TCP, two numbers that cannot cause the TeleOp drift. Only counts/mm (the X and Y pods) and the IMU heading matter.

The 2026-12-10 counts/mm values were measured mark-to-mark over 72 in, came within 0.8% of the 4-bar spec, and had 0.4–1.7% spread. They are credible, and they cannot produce 200 mm. The logs back this up. The only far→near traverse (12-12 00:36:39 → 00:37:02) ended −13.8 mm in y over 3243 mm, which is −0.43%. Its x error was −107 mm with heading at −4.9°, so heading dominated, not scale.

## 2. What the Dec 11–12 logs show

- **No drift while parked.** Over 257 s parked, the pose moved ≤3 mm and heading moved 0.1°.
- **No skip or glitch jumps.** No tick moved faster than about 1.6 m/s. CRC failures (≤12 per run) are rejected by the SDK, and the pose holds through them.
- **No gyro clipping.** The fastest turn was 312 °/s, and the rate histogram tapers smoothly with no plateau.
- **Heading is off by 2–3° at every corner check.** All four "TeleOp start → square corner → zero" legs read −2.0, −2.3, −2.6 and −2.7°. That includes an 8 s leg, so the error was already there when TeleOp started (it came from the auto or the start pose), not built up during TeleOp. **2.5° over 3 m is 130 mm.** This is the size of the reported drift.
- **Limelight fixes can't serve as ground truth as configured.** With the robot parked, single fixes jump 100–400 mm and 15–20°. The median bias is about +100–150 mm in x and −50–80 mm in y at mid-field, and near 0 at the corner. When enabled (19:05–19:36), `Vision_OdoReset` moved the pose by up to 400 mm and **heading by up to ±20°**, with alternating signs.

## 3. Findings, ranked

| # | Status | Finding | Evidence |
|---|---|---|---|
| A | **confirmed in code** | A TeleOp started without a prior auto begins at **(0,0,0)**, not at `CORNER_ZERO_POSITION`. `TeleOpRed.java:153` `OctoQuadOdo.getInstance(opModeUtilities)` builds the instance at (0,0,0) before `startOdometry(..., null)` on :154, which then reuses it. That makes the corner default at `OpModeUtilities.java:97` dead code. | This explains the 2026-12-06 note "y reads −2..31 while wall-riding, corner says 188": the error equals the corner offset, so it is not drift. Fix: delete line 153 and set `octoQuadOdo` from the instance `startOdometry` makes (or swap the two lines). TeleOpBlue inherits the same code. |
| B | **observed, cause open** | Heading is off by about −2.5° at TeleOp start, consistently across 4 runs. | Section 2. Two explanations are still open: (B1) the heading scale on real turns is about 3% low (87.4° read for a 90° turn), or (B2) the auto start pose heading doesn't match how the robot is really placed. The `IMU_HEADING_SCALAR` measurement agreed to 0.01%, but only at hand-spin speed, and nobody has checked that the board *multiplies* by it rather than divides. (B3) Every −2.x° interval began from the auto's carried pose, never from a corner zero, and the logs have no independent heading. So "the corner holds the robot at a different angle than the auto start pose assumes" fits just as well. |
| C | **confirmed in code + logs** | The Limelight rezero overwrites heading (`AprilTagConfig.REZERO_HEADING = true`, gate ±20°) from fixes that swing ±20°. Its x/y has a 100–150 mm standing bias, and there is no latency compensation. | `ResetOdometryToLimelight.java:39-60`, and `Vision_OdoReset` lines at 19:05:24, 19:35:38 and 19:36:00. Any TeleOp that uses GP2 left-stick, or auto-rezero, can *inject* the 200 mm. The class Javadoc ("x/y") and `AprilTagDetectionAction:36` ("only moves x and y") are out of date. |
| D | confirmed in code, rare | Reset writes can be lost to the odometry thread. It reads at `OctoQuadOdo:187` and writes at :216 with no lock. `ResetOdometryToPos` retries but only checks x/y (100 mm), so a lost **heading** reset can pass as "landed". `Position.reset` writes x, y and theta as separate fields, so a reader can see a torn pose. | Code only. No log shows a lost reset. |
| E | data hygiene | `CORNER_ZERO_POSITION` (278, 188) was measured on 2026-11-22 to the "wheelbase centre". Since then the TCP was flipped and moved (11-23 → 12-05 → 12-10), and it now tracks the footprint centre, about 7 mm from the wheelbase centre. A corner zero always writes heading = 0, however the robot is actually sitting. | `FieldConfig.java:87-91`, `OctoConfig.java:155`. Small (mm-level), but every lap check is measured against this point. |
| F | ruled out | Odometry loop rate, CRC glitches, I2C faults (those stop the pose rather than corrupt it), stationary IMU drift, gyro saturation, and the delta-rotation math in `OctoQuadOdo` (checked by hand; mirror and rotation are consistent). | Section 2, plus SDK `OctoQuadImpl.java:686-720`. |

## 4. Next robot run (TeleOp, Darren driving; each corner zero logs the pose just before it)

Pull the logs right after the run, and check `adb logcat -g` ≥ 16M first.

1. **Disable the Limelight rezero for this run.** Leave GP2 left-stick alone and auto-rezero off. Otherwise C pollutes everything.
2. Start TeleOp **with no auto**. Square the robot in the near corner and press GP2 B. Record the pose before the zero: this checks A.
3. **Heading-scale test (B1):** zero in the corner, do 5 full spins CW at full stick, push back flush and square, then zero. Repeat CCW. Repeat both at about half speed. If the error is around 5×360×3% ≈ 50°, the scale is wrong. If it grows with speed, the scale depends on rate. If it is about 0, B1 is out.
4. **Start-pose test (B2):** run the auto, stop it, then with no TeleOp driving push the robot square into the corner and zero. A −2.5° reading here (with step 3 clean) means the auto's start or placement is wrong, or that the auto's own turns are under-read.
5. **Scale check:** zero at the near corner, drive one straight run to the far corner (278, 3417.5), square up, and press GP2 Back. Read the y error. Return trips to the same corner cannot show this.

Until A is fixed and C is decided, **don't measure anything again**. The constants are not what's broken.
