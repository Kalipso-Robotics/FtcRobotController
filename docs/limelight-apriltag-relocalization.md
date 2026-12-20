# Limelight AprilTag relocalization: from detection to robot pose

This note describes the current Limelight 3A localization path in this repository. The short version: the Limelight reports tag poses in its camera frame; the robot converts those observations to field coordinates using the configured tag locations and camera/turret geometry; several frames are averaged into an offset from odometry; a separate reset action applies that offset to the live pose.

## Coordinate frames and units

- **Robot pose:** `Position(x, y, theta)` uses millimetres and radians. The robot-local frame used by the vision transform is `x = forward`, `y = right`.
- **Field pose:** the code uses an alliance-specific field frame, with coordinates in millimetres. Red has its origin at the top-left of the team top-view (`+x` right, `+y` down); blue is rotated 180 degrees (`+x` left, `+y` up). The field is treated as symmetric, so the same measured field geometry is used in each alliance frame.
- **Limelight camera frame:** tag position is `x = right`, `y = down`, `z = out of the lens` (forward). Its measurements are converted to millimetres; the localization math is planar, with camera pitch used to infer tag height.

## Data flow

1. **Acquire a new Limelight frame.** `AprilTagDetectionAction` owns an `AprilTagCamera`, defaulting to `LimelightAprilTagCamera`. The Limelight adapter selects pipeline 0 and reports normalized `TagObservation`s. The action polls on the vision executor, skips repeated frame IDs, and ignores invalid or cached Limelight results older than `MAX_LIMELIGHT_STALENESS_MS` (100 ms).
2. **Convert the Limelight result.** For each fiducial, `LimelightAprilTagCamera` reads the SDK's tag-in-camera pose and camera-in-tag pose. The former supplies the tag's camera-frame `x/y/z`; the latter supplies the camera's planar angle relative to the tag. The adapter converts these into `TagObservation`'s common millimetre/radian conventions. Tilt and roll are not used in the robot's 2D pose.
3. **Choose the tag's field location.** `HiveStateDetectionAction.solve()` keeps only tags belonging to this alliance's Hive: red A = IDs 34–37, red B = 30–33; blue A = 42–45, blue B = 38–41. Each known tag has different configured 3D heights for its Cell-up and Cell-down positions. The solver estimates tag height from the camera observation and the configured camera pitch/height, then selects the matching tag location if it is within `TAG_HEIGHT_TOLERANCE_MM` (120 mm). A tag between neither/both height bands is not used for position and is treated as a possible Hive tip.
4. **Transform tag position into the robot frame.** The tag's measured camera-relative position is levelled using `CAM_PITCH_DEG` (35 degrees): `tagForward = z*cos(pitch) + y*sin(pitch)`, `tagUp = z*sin(pitch) - y*cos(pitch)`, and `tagRight = x`. The code combines the configured camera mount (`TURRET_REL_CAM_POS`, currently about 108.3 mm forward of the turret pivot) with the turret pivot offset and commanded turret angle to get camera-in-robot. It then transforms the tag's forward/right vector from camera coordinates into robot coordinates. The camera height is currently configured as 384.12 mm.
5. **Solve robot field x/y.** With at least two tags separated by the configured minimum baseline (90 mm), the solver fits a heading that best aligns the tag positions in robot coordinates with their known field positions. Otherwise it uses the current odometry heading for the x/y calculation. For each tag, the robot position is the known field tag position minus the robot-to-tag vector rotated by the selected heading; those per-tag robot positions are averaged. The frame is rejected as a position fix if tags disagree by more than `MAX_TAG_SPREAD_MM` (150 mm), or if the average robot position is outside the configured field bounds.
6. **Smooth across frames and publish an offset.** Only a new frame while the turret is still can contribute. `HiveStateDetectionAction` stores up to five recent frames, discarding entries older than 300 ms, and needs at least two usable position fixes. It averages each fix's difference from odometry at that frame, then adds that average difference to odometry **now**. This keeps the correction from snapping the pose back to where the camera saw the robot if it moved during the window. The resulting fix and its offset are published through `SharedData`; this is not yet a change to the odometry pose.
7. **Apply the correction to odometry.** `ResetOdometryToLimelight` consumes a published fix only if it is no older than `MAX_FIX_AGE_MS` (150 ms) and the turret is not moving. It adds the saved x/y offset to the current pose, writes the result to both wheel and wheel+IMU pose slots, records an odometry jump, and clears the consumed fix. In TeleOp, GP2 left-stick click requests this reset; GP2 right-stick click toggles the post-shot auto-rezero behavior.

## Heading behavior right now

The solver can estimate heading from two or more suitably separated tags. However, `AprilTagConfig.REZERO_HEADING` is currently `false`. Therefore, although a tag-derived heading may be present in the published fix (and may be used while calculating x/y), `ResetOdometryToLimelight` leaves the live odometry heading unchanged. With one tag or insufficient tag spacing, even the solver's x/y estimate uses the current odometry/IMU heading.

## Limelight setup and important limits

- The code switches to Limelight pipeline 0. That pipeline is expected to be configured on the Limelight for AprilTag 36h11 with an 82.55 mm tag size and no ID filter; the code filters to this alliance's Hive tags afterward.
- Camera mount, camera pitch/height, Hive tag positions, and alliance frame all affect the result. Incorrect geometry can produce a plausible but wrong field pose.
- The turret has no encoder. Vision uses its commanded angle and refuses to publish/apply a correction while the turret is moving; a servo that did not reach its commanded angle can still bias a stationary fix.
- Limelight frame age is checked, but the pose calculation uses the robot's odometry and commanded turret angle when the frame is processed, not a fully latency-compensated pose at exposure time. Corrections are safest while the robot and turret are settled.
- This is a discrete odometry reset/correction, not a continuously weighted sensor-fusion filter. Wheel/IMU odometry continues between corrections.

## Code map

- `vision/apriltag/LimelightAprilTagCamera.java` — Limelight lifecycle, frame validity/staleness, and SDK-pose conversion.
- `vision/apriltag/TagObservation.java` — normalized camera/tag observation convention.
- `actions/cameraVision/AprilTagDetectionAction.java` — polling and newest-frame handoff.
- `actions/cameraVision/HiveStateDetectionAction.java` — tag height/location selection, camera-to-robot transform, field pose solve, frame window, and fix publication.
- `decode/configs/AprilTagConfig.java` — camera calibration, tag IDs/field geometry, and thresholds (including current heading-reset switch).
- `decode/configs/TurretConfig.java` — turret pivot and commanded-angle conventions.
- `localization/ResetOdometryToLimelight.java` — checks freshness/motion and applies the published correction.
- `utilities/SharedData.java` — shared odometry pose, fix, offsets, and fix age.
