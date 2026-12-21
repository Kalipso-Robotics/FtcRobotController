# Research: Limelight rezero from bundled field maps

All items resolved. Each: Decision, Rationale, Alternatives.

## R1. Where the field maps live and how they load

- **Decision**: Copy the four `.fmap` files to `TeamCode/src/main/resources/fieldmaps/`. Load them once with Gson through the class loader, like `DecideParams` loads `autoparams/`. If any file is missing or malformed, `FieldMap.tryLoad()` returns null with a reason ("fieldmaps/X missing: full install from Android Studio needed").
  - **`LimelightTagPoseTest` treats that as fatal** and stops at INIT showing the reason.
  - **TeleOp and autos must not crash.** They keep running: the Limelight rezero is disabled (`RezeroResult` reason `NO_FIELD_MAP`), a telemetry warning appears, and the Hive vote still works because it uses tag heights only (R8).
- **Unverified**: that Sloth-loaded classes see APK resources through the app's parent class loader. `DecideParams` falls back silently when its JSON is missing, so it proves nothing here. The first test-OpMode run settles it.
- **Rationale**: One copy serves laptop JUnit and the robot. Gson already ships in main code. **Checked 2026-12-20:** the Sloth jar (`TeamCode/build/libs/to_load.jar`) holds only dex and **no resources**. Resources reach the robot only through a full APK install, and Sloth-loaded classes still see them through the app's parent class loader. So the maps change only on a full install, which is rare. A loud failure stops a stale or empty map from passing silently, the way `DecideParams` falls back to defaults today.
- **Alternatives**:
  - `adb push` to `/sdcard/FIRST/limelight/fieldmaps/`: no rebuild needed to change a map, but that's a second copy, and the laptop tests would read a different one. Rejected because you asked for bundling. It's easy to add later as an override.
  - Hand-copied Java constants: what we have today. Rejected; that's the thing this feature removes (FR-001).

## R2. Reducing 4 maps to 2 poses per tag

- **Decision**: For each tag ID, collect its 4×4 transforms from all four maps and dedupe by position (more than 1 mm apart counts as distinct). Exactly 2 must remain. Label the higher one UP and the lower one DOWN. Also check `size == 82.55`.
- **Rationale**: Checked 2026-12-20. Every tag has exactly two transforms: z = 1.265 m or 0.902 m, x shifted 38 mm, and the horizontal component of the face normal flips sign (±0.50). The 4 maps are combinations of the two Hives' states, so nothing else is needed.
- **Alternatives**: Keep 4 whole maps and pick one per frame. Rejected: that's coarser, because both Hives get the same choice, and it's what MegaTag does.

## R3. Frames and units

- **Decision**: Do all 3D math in the field map's own frame (metres, right-handed, origin at field centre, z up). Convert only the final planar camera pose into ours, using the verified formula from memory `limelight-fmap-frame-conversion`:
  `x_ours = C + 1000·y_ll`, `y_ours = C + 1000·x_ll`, `θ_ours = π/2 − yaw_ll`, with `C = FieldConfig.FIELD_MM / 2`.
  For BLUE, apply the 180° field rotation afterwards: `(FIELD_MM − x, FIELD_MM − y, θ + π)`.
- **Rationale**: Our red frame swaps x and y, which is a reflection. Doing 3D rotations in our frame would silently flip rotation signs. The field is point-symmetric (red tag 34 at (+0.333, −0.489) ↔ blue 42 at (−0.333, +0.489)), which matches how `AprilTagConfig` treats blue today.
- **Alternatives**: Convert the maps into our frame at load time. Rejected because of the reflection problem.

## R4. Solving one tag with no Euler angles

- **Decision**: Use only two Limelight **position** vectors per tag:
  - `p` = camera position in target space (`getCameraPoseTargetSpace().getPosition()`);
  - `t` = tag position in camera space (`getTargetPoseCameraSpace().getPosition()`).

  Steps:
  1. **Pick the candidate from the tag height.** This is the robot-proven path and needs neither the axes nor `p`. Level `t` with `CAM_PITCH_DEG` to get `forward`, `right` and `up`; then `tagHeight = CAM_HEIGHT_MM + up`. Keep the candidate whose `pos.z` is within `TAG_HEIGHT_TOLERANCE_MM`; if neither is, the tag is **between**. This is the same math as today's height bands, so the Hive vote can't be broken by a wrong `AXES_TARGET_TO_TAG`.
  2. `p_tag = AXES_TARGET_TO_TAG · p`: one fixed permutation into the fmap tag axes. Then `camInField = tagPos + R_tag · p_tag` (3D) for the chosen candidate. Its `z` is the **camera-height sanity readout** (≈ 384 mm). It's not a gate.
  3. Camera yaw: `yaw = atan2(tag − cam)_field + atan2(right, forward)`. The sign is pinned by the round-trip test.
  4. Approximate camera pitch for the sanity line: elevation of the tag seen from the camera on the field, minus its elevation in the camera image.

## R4b. Where x/y comes from (single-tag rotation noise)

- **Decision**: Two passes over the window.
  - **θ**: the median of every sample's chain heading (from R4 step 3 through the R5 chain).
  - **x/y**: for each sample, `robotXY = tagFieldXY − R(θ_median) · tagInRobot`. Here `tagInRobot` is the levelled `t` taken through the DECODE chain `cam → turret → robot`, which is the robust translation and uses no PnP rotation. Then take the median.
  - `Vision_Frame` also logs the single-pass, `p`-based x/y (`visXp`, `visYp`), so the robot run can compare the two.
- **Rationale**: Position from `p` carries the PnP rotation error times the range: 3° at 1.5 m is about 80 mm. The noiseless round trip (SC-001) can't show that. `t` is the well-determined part of PnP. Using the heading averaged over the window, rather than each sample's own, divides the heading noise before it multiplies the range.
- **When the heading isn't applied** (`TOO_BIG`, or the post-shot rezero), x/y is written from `poseOdoHeading`, computed as `tagField − R(θ_odometry)·tagInRobot`. A rejected or not-yet-trusted vision heading therefore never moves x/y. The spread gate can't catch a bias every sample shares, such as wrong axes or a turret off its commanded angle. Added 2026-12-20 after review.
- **Test-driven**: T006 adds a perturbation case. It rotates `p` by 2–3° and scales `t` by 1%, then reports both x/y errors at 1.5 m. If the `p`-based error is ≤ 30 mm on the laptop **and** on the robot, the single pass can replace the two-pass version later.
- **Alternatives**: Single pass with `p` (simplest, noisiest). Odometry heading for x/y (the current approach), rejected because the point is to fix heading.
- **Rationale**: The SDK builds `Pose3D` from Limelight's `[x, y, z, a3, a4, a5]` by calling `new YawPitchRollAngles(a5, a4, a3)` (`LLResult.createPose3DRobot`, SDK 11.0.0). DECODE showed on the robot that `a4`, labelled "pitch", was actually the turn about the tag's vertical axis. So the labels don't match the physical axes, and the order the angles combine in can't be checked on the laptop. With positions only, one permutation is the whole unknown, and the camera-height check catches a wrong permutation on the very first frame: the camera would come out metres off 384 mm.
- **Default `AXES_TARGET_TO_TAG`**: tag X (out of the face) = −z_t, tag Y = +x_t, tag Z = −y_t. That's a proper rotation (det = +1). It comes from DECODE's robot-proven use of `−camInTagZ` as distance in front of the tag, plus Limelight's target space (x right, y down). **Unverified on the Hive tags until the first robot run.**
- **Alternatives**:
  - Use `Pose3D` orientations: needs the Euler convention. Rejected (FR-005).
  - The current height-band method for x/y plus IMU heading: no vision heading at all. Rejected, because heading rezero is the goal.
  - MegaTag 1 botpose: needs map swapping and a zero camera pose. Rejected earlier.

## R5. The DECODE-style chain (planar)

- **Decision**:
  ```
  camInField    = (from R4, converted per R3)
  turretInField = CAM_IN_TURRET.inverse().toNewFrame(camInField)
  robotInField  = turretInRobot(turretAngle).inverse().toNewFrame(turretInField)
  ```
  `CAM_IN_TURRET = AprilTagConfig.TURRET_REL_CAM_POS` (108.262, −0.5, 0). `turretInRobot(a) = (ROBOT_REL_TURRET_POINT, a)`. Add `Position.inverse()`.
- **Rationale**: `a.toNewFrame(b)` means "a is expressed in frame b; give it in b's parent", so the chain reads left to right. DECODE's link (`ROBOT_REL_TURRET_POINT` with `−turretAngle`, offset not rotated) was not a true inverse. That commit history says "turret limelight not working was never working". `Position.relativeTo` is a plain subtraction, not a frame inverse.
- **Alternatives**: Matrix math everywhere. Rejected because it's harder to read, and readability is the point.

## R6. Combining samples

- **Decision**: A sample is one tag in one frame, taken only while **the turret and the robot were both still** (same thresholds as R7). The window is cleared whenever the robot moves, so driving up, stopping and pressing A never mixes in poses from the approach.
  - Keep a ring buffer of the last 64 samples, with timestamps. Each sample stores the chain θ, the tag's field x/y and `tagInRobot` x/y (for R4b), plus the `p`-based x/y used for logging.
  - The vision pose is computed as in R4b: θ is the median of each wrapped difference from the newest θ, added back afterwards; then the medians of x and y.
  - Spread is the largest sample distance (mm) and angle (deg) from the median.
  - Only the last 1.0 s counts.
- **Rationale**: At 13 fps with about 4 tags, that's about 52 samples per second, so 64 slots hold 1 s with no allocation. The median ignores a flipped tag. Overwriting needs the robot parked anyway, so a 1 s window costs nothing.
- **Alternatives**: Mean: one flipped tag drags it. The current 300 ms / 5-frame offset window: built for a moving robot, which we no longer need.

## R7. Gates and the overwrite

- **Decision**:
  - "Robot still" means |v| ≤ 20 mm/s and |ω| ≤ 5°/s, from `SharedData.peekOdometryWheelIMUVelocity()`, which is in mm/ms and rad/ms (set by `OctoQuadOdo` line 255).
  - "Turret still" means `!turret.isMoving()`.
  - Minimum samples: 6. Maximum spread: 50 mm / 3°. The heading gate is `MAX_HEADING_FIX_DEG`, **lowered from 20 to 5 (TODO-measure)**. Measured drift is about 2.5°, and the spread gate can't see a bias every sample shares, such as the turret 5° off its commanded angle or a wrong axis guess.
  - The new flag `REZERO_HEADING_AFTER_SHOT = false` controls the `ShootAllAction` path.
  - Write both WheelIMU and Wheel poses. On the next update, if the pose is **closer to the old pose than to the written one** (x/y and heading checked separately; `RezeroDecision.needsRewrite`), write it again once and log `rewrites=1`. A fixed 50 mm / 2° threshold would miss the typical lost write, since parked fixes are only 10–50 mm.
  - `NO_FIELD_MAP` only when `FieldMap.tryLoad()` failed. Maps loaded but no frame yet, or a pose older than 1 s (Limelight stalled), counts as `FEW_SAMPLES` (`RezeroDecision.rezeroInput`).
- **Rationale**:
  - `OctoQuadOdo` adds board-heading changes onto the stored pose (`offset = prev.getTheta() − lastBoardTheta`, line 242), so an overwritten θ sticks.
  - The read-modify-write race (memory `limelight-rezero-race-possible`) is real in code. `ResetOdometryToPos` already retries for the same reason.
- **Alternatives**: Keep the offset method. Rejected, because you asked for overwrite.

## R8. Hive state

- **Decision**: Keep `HiveStateDetectionAction`'s frame-vote window exactly as it is.
  - The per-tag up/down is the same tag-height comparison as R4 step 1. It's checked against `AprilTagConfig.cellTagHeightMm(up)`, the z part of today's CAD formula, which is kept. `FieldMapTest` asserts the fmaps agree with it within 1 mm.
  - So the vote needs neither the axes nor the field map, and it keeps working if the maps fail to load.
  - "Between" still counts as tipping. Only our own 8 tags vote.
- **Rationale**: Autos (`ShootSecondCheckAuto` and others) depend on its timing, and FR-013 says that behaviour doesn't change.

## R9. Logging

- **Decision**: `KLog.d` with suppliers. Tags `Vision_Tag`, `Vision_Frame` and `Vision_Rezero`, written as `key=value` with the same names as the screen. Off in matches (`KLog.DEBUG` defaults to false; `LimelightTagPoseTest` calls `KLog.setDebug(true)`; `KOpMode` resets it). `Vision_Frame` carries `solveUs` for SC-005.
- **Rationale**: Already in place since `49b4cfbb`. Suppliers cost nothing when logging is off.
