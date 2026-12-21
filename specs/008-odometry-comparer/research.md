# Research: Odometry Comparer (spec 008)

All findings come from reading the code on 2026-12-20. Nothing here was measured on the robot.

## R1. Heading convention

- **Decision:** every heading and pose is **CW-positive, robot frame**, the same as the match pose.
  - **octo:** `sign · heading_rad`, where `sign = MIRROR_BOARD_FRAME ? −1 : +1`. This is the same flip as `OctoConfig.toRobotFrame`.
  - **hub:** `−yaw`, the same negation as `Odometry.getIMUHeading()` and `CompareOdometryTest.getImuHeadingRad`.
  - **pod:** `(leftMM − rightMM) / TRACK_WIDTH_MM`, the same as `OctoConfig.monitorHeadingDeg`. Each pod uses its own counts/mm.
- **Rationale:** these three conversions already exist and agree. `RawSensors` slots stay in the board/hub convention (spec 004 says raw means raw), so the conversion happens in the comparer, and only once.
- **Check:** `quickstart.md` step 2, a hand turn of +90° CW, should move all three headings by about +90°.

## R2. Each heading accumulates wrapped deltas, never the absolute angle

- **Decision:** each heading = start θ + Σ wrap(Δraw).
  - The hub delta is divided by `HUB_IMU_HEADING_SCALAR = 1.032`. This value is moved out of `CompareOdometryTest` into `OdometryComparer`. It is a measured constant (fit on 2026-10-03), so it is not Dashboard-tunable.
  - The octo heading needs no scalar here, because the board already applied `IMU_HEADING_SCALAR`.
- **Rationale:** scaling an absolute wrapped yaw adds about 11° of error at every ±180° crossing (documented in `CompareOdometryTest`). Accumulating deltas also gives continuous headings for multi-turn runs.
- **The raw `hub_yaw` is logged too**, so an unscaled hub heading can still be recovered.

## R3. Dead-reckoning step = `LegacyOdometry` without the fallback

- **Decision:** port `CompareOdometryTest.LegacyOdometry.update` as a nested `Track` in `OdometryComparer`, with dθ supplied by the caller:
  - forward = `((T − r)·Δright + r·Δleft) / T`, where `r` = right pod's distance right of the TCP (`−mirror · TCP_OFFSET_MM_Y`). This equals `(Δl + Δr)/2` when the TCP is mid-track.
  - strafe = `Δback − perpFwd · dθ`, where `perpFwd = −TCP_OFFSET_MM_X`, and back mm = `sign · counts / COUNTS_PER_MM_Y` (same flip as `toRobotFrame`).
  - arc correction when `|dθ| ≥ 1e-4`.
  - rotate by the **previous** heading, then add.
- **Rationale:** this is last year's `Odometry` algorithm with this robot's `OctoConfig` geometry. `Odometry` itself uses `DrivetrainConfig` (last year's robot: track 310 mm, back offset −91 mm), which would be wrong here.
- **No fallback** (FR-005): `isUnhealthy` and the 11° spike gate are dropped.
- **Alternative rejected:** calling into `Odometry`'s private methods. They are instance methods tied to hardware reads and last year's constants.

## R4. Likely cause of the 2026-12-11 "thousands of mm off while still" log

- **Finding (from code, not verified against the log, which isn't on this machine):** `CompareOdometryTest` calls `legacy.update(...)` every loop, including **before the first B (zero)**. Until then, the `raw*Offset` fields are 0 and the legacy `prev*MM` are 0. So the first update integrates the board's entire accumulated count register as one delta. At about 20 counts/mm, any non-zero register at start gives metres of jump.
- **Decision:** the comparer **seeds its previous counts and headings from the first valid sample and integrates nothing on that sample**. Zeroing re-seeds the same way. A unit test covers this, with non-zero counts at start giving pose = start pose.

## R5. Wiring, thread safety, carry-over

- **Decision:**
  - `startOdometry(..., Position start, boolean compare)` is a new overload. The existing 5-argument method calls it with `false`.
  - With `compare` true and the OctoQuad path: it creates `new OdometryComparer(opModeUtilities, startPose)`, then calls `octoQuadOdo.setComparer(it)` and `octoQuadOdo.setHubImu(imuModule)`.
  - With `compare` false: it calls `setComparer(null)` and `setHubImu(null)`.
- **Why this matters:** `OctoQuadOdo` is a singleton that survives OpModes when `start == null`. Setting both fields on **every** `startOdometry` makes carry-over impossible (FR-008).
- **`OdometryConfig.PUBLISH_HUB_IMU` is deleted.** `publishHub()` reads the hub when `hubImu != null`. Today it is only referenced by `OctoQuadOdo` and comments in `OpModeUtilities` and `CalibrateOdometryPods`, and `SharedData.getHubImu()` has no reader in main code.
- **Start pose:** the pose `startOdometry` resolved (`fresh`, or for a reused instance the current match pose).
- **Threads:**
  - `update(...)` runs on the odometry thread.
  - `reset(pose)` and `mark(label, truth)` are called from the OpMode thread.
  - All three are `synchronized` on the comparer. OpMode calls are rare, so contention is negligible.
  - Telemetry reads a `volatile` immutable `Snapshot` that is replaced each tick (same pattern as `RawSensors`).
- **Shutdown:** the comparer is closed (flush plus close) from the `finally` block of the OctoQuad executor loop in `runOdometryExecutorService(ExecutorService, OctoQuadOdo)`, so the file closes when the OpMode stops.

## R6. Match-pose rezero detection

- **Decision:**
  - `OctoQuadOdo.updateAll` already re-reads `prev = SharedData.getOdometryWheelIMUPosition()` every tick.
  - It keeps the last pose it wrote. If `prev` differs from that pose (any of x, y, θ by more than 1e-9), someone else wrote the match pose: a Limelight rezero, `ResetOdometryToPos`, or a test reset. It then calls `comparer.matchPoseChanged(prev)`, which writes one `EVENT match_reset` row.
- **Rationale:** this catches every writer in one place without touching `ResetOdometryToLimelight` or `ResetOdometryToPos`.

## R7. Output sinks

- **CSV:**
  - `KFileWriter("OdoCompare", ...)` gives `RobotLogs/OdoCompare_<time>.csv` and already streams through a `BufferedWriter`.
  - It is flushed every 50 rows (about 0.5–1 s) and on close.
  - If the constructor throws, the comparer logs once to logcat, shows `file=FAILED` in the snapshot, and keeps computing (spec edge case).
- **Row building:** one reused `StringBuilder`, no `String.format`, no per-tick allocation beyond the `Snapshot`.
- **Logcat:**
  - written with `android.util.Log.i("OdoCompare", ...)` directly, **not** through `KLog`, so its on/off is independent of KLog debug (FR-018);
  - `key=value` pairs separated by spaces, which `FtcRobotController/tools/logcat_grapher.py` parses;
  - tick lines at most every `LOGCAT_PERIOD_MS = 100` (about 10 Hz);
  - events always written;
  - its own on/off is the `LOGCAT = true` constant.

## R8. `CompareOdometryTest` rework

- **Decision:**
  - The OpMode stops talking to the board. It calls `startOdometry(..., START, true)`.
  - **Still gate:** reads `SharedData.getOctoLocalizer()` (vx, vy) and `getOctoImu()` (turn rate) with the existing thresholds.
  - **B:** `comparer.reset(start)` plus `SharedData.setOdometryWheelIMUPosition(start)`.
  - **A:** `comparer.mark("TRIAL", start)`. **X:** `comparer.mark("CHECK", checkPose)`.
  - Its private `LegacyOdometry`, the hub freeze detector, the board reads, the software count zeroing and its own CSV are deleted. The comparer's file replaces its CSV.
  - `OdometryPathSummary.csv` FREEFORM appends are kept if they can be fed from the snapshot.
- **Rationale:** FR-007 (one copy of the algorithm) and SC-007 (no new OpModes). Driving with gamepad1 stays: the spec allows a driver-run lap for a test OpMode, and calibration OpModes stay hand-pushed.
- **Drop:** the hub freeze detector. `hub_valid` is per tick in the file, and a frozen hub shows up as WHEEL_HUB diverging, which is exactly what this tool is meant to show.
