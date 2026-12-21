# Feature Specification: Limelight rezero from bundled field maps (x, y and heading, overwrite)

**Feature Branch**: `master` (no branch; Darren owns git)
**Created**: 2026-12-20
**Status**: Draft
**Input**: User description: "The tags should also rezero heading, use the structure of transformations like the OG (DECODE version) that is easy to read, and just overwrite odometry. Bundle the .fmaps but make the checks very fast and lightweight. Clean, debuggable test file with logging."

## Context

The Limelight rezero today (`HiveStateDetectionAction.solve` → `ResetOdometryToLimelight`) gets each tag's field spot from hand-copied constants (`AprilTagConfig.tagFieldXYZ`), picks up/down from height bands, fits heading from the spread of 2+ tags (noisy: ±15–20°, so heading rezero is off), and adds an averaged *offset* to odometry. Last season's DECODE code solved one tag with a readable `robot → turret → camera → tag → field` chain and overwrote the whole pose.

This feature makes the four Limelight field maps (`biobuzz_{start,red_tipped,blue_tipped,both_tipped}.fmap`) the source of truth for tag poses, solves each tag with a DECODE-style chain that also yields heading, and overwrites odometry x, y and θ when the robot is parked.

## User Scenarios & Testing *(mandatory)*

### User Story 1 - Each tag says where the robot is, using the field maps (Priority: P1)

A programmer looks at one or more Hive tags with the robot parked. Each visible tag (either alliance, Hive up or tipped) gives a full robot pose (x, y, θ) worked out from that tag's pose in the bundled field maps, through one readable chain of transforms.

**Why this priority**: Everything else (rezero, test screen) consumes this. It is also the piece that removes the hand-copied tag constants.

**Independent Test**: Laptop JUnit only. Place a robot at a known pose, synthesize what the Limelight would report for a tag, run the solver, get the same pose back. No robot needed.

**Acceptance Scenarios**:

1. **Given** the four bundled field maps, **When** the app starts, **Then** every tag 30–45 has exactly two candidate poses (UP and DOWN) and they match today's `AprilTagConfig.tagFieldXYZ` to within 0.5 mm for both RED and BLUE frames.
2. **Given** a robot at a known pose with any turret angle, **When** a synthesized observation of any tag is solved, **Then** the robot pose comes back within 1 mm and 0.1°.
3. **Given** an observation of a tag whose Cell is tipped, **When** it is solved, **Then** the DOWN candidate is chosen (tag height check) and the pose is still correct.
4. **Given** an observation whose tag height fits neither candidate within tolerance, **Then** the tag gives no pose and is reported as "between" (Hive moving).

---

### User Story 2 - Rezero overwrites odometry x, y and θ when parked (Priority: P1)

The driver (GP2 left-stick click in TeleOp), `ShootAllAction` (after shooting) or the test OpMode asks for a rezero. If the robot and turret are still and the tags agree, odometry is overwritten with the vision pose; otherwise nothing changes and the reason is logged.

**Why this priority**: This is the feature's purpose: fix drift in x, y and heading.

**Independent Test**: Laptop JUnit on the decision function (inputs: samples, velocities, turret moving, odometry pose → APPLIED/SKIPPED + reason + new pose). Robot: park near a Cell, press rezero, odometry jumps to the vision pose.

**Acceptance Scenarios**:

1. **Given** the robot is still, the turret is still, ≥ 6 tag samples in the last 1 s and they agree, **When** rezero is requested, **Then** odometry x, y and θ are overwritten with the vision pose.
2. **Given** the robot is moving (> 20 mm/s or > 5°/s), **Then** the rezero is SKIPPED with reason `robotMoving`.
3. **Given** the turret is moving, **Then** SKIPPED `turretMoving`.
4. **Given** fewer than 6 samples, **Then** SKIPPED `fewSamples`.
5. **Given** samples spread more than 50 mm or 3°, **Then** SKIPPED `tagsDisagree`.
6. **Given** the vision heading differs from odometry by more than `MAX_HEADING_FIX_DEG` (lowered 20° → 5°, TODO-measure), **Then** only x and y are overwritten and the log says `heading=tooBig`.
7. **Given** the rezero comes from `ShootAllAction`, **Then** heading is overwritten only when `REZERO_HEADING_AFTER_SHOT` is on (default off until the robot check passes).
8. **Given** the odometry thread overwrote the rezero within one loop (known possible race), **Then** the rezero writes again (once) and logs it.

---

### User Story 3 - A test OpMode that shows the chain and says pass/fail (Priority: P2)

A programmer runs `LimelightTagPoseTest`, pushes the robot near a Cell and reads, top to bottom: can it rezero now, is vision right (error vs odometry, PASS/FAIL), are the camera checks sane (height, pitch, spread), and which tag is the odd one out. Every screen line has a matching `KLog` line with the same names, so a run can be rebuilt from logcat.

**Why this priority**: Without it the first robot run can't tell an axis mistake from a noisy tag from a bad turret angle. Needed before US2 is trusted on the field, but US1/US2 can be unit-tested without it.

**Independent Test**: Robot run per `quickstart.md`; then `adb logcat -d | grep KLog_Vision_` reproduces every number on the screen.

**Acceptance Scenarios**:

1. **Given** the OpMode is running, **Then** the screen shows, in order: status line (alliance, turret mode/angle, still or moving), RESULT (odometry, vision, error with PASS/FAIL at 30 mm / 2°), SANITY (camera height vs 384 mm, camera pitch vs 35°, spread), PER TAG table, button legend, last rezero result.
2. **Given** A is pressed, **Then** the same rezero as US2 runs and the last-rezero line shows APPLIED (what moved) or SKIPPED (reason).
3. **Given** any frame, **Then** logcat has one `Vision_Tag` line per tag, one `Vision_Frame` line per frame and one `Vision_Rezero` line per request, `key=value`, same names as the screen.
4. Buttons are only: A rezero, B turret auto-aim on/off, LB/RB turret −/+10°, Y clear.

---

### Edge Cases

- No tags in view (corner of the field, > ~1.4 m): no samples, rezero SKIPPED `fewSamples`; screen says "no tags".
- One tag only: still gives a full pose (single-tag heading); the sample-count gate still requires 6 samples (frames × tags).
- A tag flips (bad PnP): median across tags and frames ignores it; the PER TAG "vs median" column shows it.
- Hive swinging: candidate check fails → tag reported "between", gives no pose, counts as tipping for the Hive vote (unchanged behavior).
- Field map file missing or malformed (e.g. a Sloth deploy onto an APK installed before the maps existed): the test OpMode stops at INIT with the file name. Match OpModes keep running with the rezero disabled and a warning, never a crash or a silent zero pose.
- Blue alliance: same maps, converted with the 180° field rotation.
- Opponent tags: give poses (more samples); only our own tags vote on our Hive state.
- Driver drives up, stops and presses rezero at once: the window was cleared while moving, so it SKIPS `fewSamples` until about 0.5 s of still samples exist; it never mixes approach poses in.

## Requirements *(mandatory)*

### Functional Requirements

- **FR-001**: The four `.fmap` files MUST be bundled in the app resources and loaded once at startup; tag poses MUST NOT be hand-copied into Java.
- **FR-002**: The loader MUST reduce the four maps to exactly two poses per tag (UP, DOWN by height) and fail loudly otherwise, or if a tag size is not 82.55 mm.
- **FR-003**: Per frame cost MUST be bounded: no file or JSON work after startup, a fixed small amount of arithmetic per tag (two candidate checks), well under 1 ms per frame on the Control Hub.
- **FR-004**: Each tag's robot pose MUST be computed by a readable chain: field map pose → camera in field → turret in field → robot in field, each link a named step using an explicit inverse.
- **FR-005**: The solver MUST NOT depend on the Limelight's Euler-angle convention; only positions reported by the Limelight, the field-map rotation and the known camera pitch.
- **FR-006**: The UP/DOWN choice per tag MUST compare the tag height measured from the tag-in-camera position (camera pitch + `CAM_HEIGHT_MM`, today's proven method) with each candidate's height, within `TAG_HEIGHT_TOLERANCE_MM`. Neither → "between". It MUST NOT depend on `AXES_TARGET_TO_TAG` or the field map, so the Hive vote survives a wrong axis guess or a missing map.
- **FR-007**: All 16 tags MUST contribute poses; only our alliance's 8 tags vote on our Hive state.
- **FR-008**: The vision pose MUST be the median over all tag samples in the last 1.0 s taken while the turret **and the robot** were still. The window MUST be cleared when the robot moves. θ = median chain heading; x/y = median of (tag field x/y − R(median θ)·tag-in-robot) (research R4b). Spread = largest distance (mm) and angle (deg) of a sample from the median.
- **FR-009**: Rezero MUST overwrite `SharedData` WheelIMU (and Wheel) pose with the vision pose, only if all gates in US2 pass; otherwise change nothing.
- **FR-010**: After writing, rezero MUST check the next odometry loop kept the pose and rewrite once if not.
- **FR-011**: Heading overwrite MUST be skipped (x/y still applied) when |vision θ − odometry θ| > `MAX_HEADING_FIX_DEG`, and for `ShootAllAction` unless `REZERO_HEADING_AFTER_SHOT` is on.
- **FR-012**: `LimelightTagPoseTest` MUST show the screen in US3 and log `Vision_Tag`, `Vision_Frame`, `Vision_Rezero` lines with matching names.
- **FR-013**: The old offset/window/height-band localization code and `AprilTagConfig.tagFieldXYZ` MUST be removed once nothing calls them. Hive-state behavior (used by autos) MUST be unchanged.
- **FR-014**: Match OpModes MUST NOT log per-frame vision lines (KLog stays off by default; only the test turns it on).
- **FR-015**: If the field maps fail to load, `LimelightTagPoseTest` MUST stop at INIT showing why. TeleOp and autos MUST keep running, with the Limelight rezero disabled (reason `noFieldMap`) and a telemetry warning; the Hive vote keeps working.

### Key Entities

- **FieldMap**: the 16 tags × 2 candidate poses, in the field map's own frame, plus each pose's inverse; loaded once.
- **TagPose**: one candidate: tag id, UP/DOWN, 3D position and rotation.
- **TagFix**: one tag in one frame: id, chosen candidate (or between), camera height, camera pitch, camera in field, robot in field, turret angle.
- **VisionPose**: median robot pose of the window, sample count, spread.
- **RezeroResult**: APPLIED / SKIPPED, reason, from-pose, to-pose, heading applied or why not.

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001**: Round-trip unit test: every tag, both candidates, turret −90°..+90°, both alliances: recovered pose within 1 mm and 0.1°.
- **SC-002**: Parked 1–2 tiles from a Cell, the test screen shows error vs a tape-measured pose ≤ 30 mm and ≤ 2°.
- **SC-003**: With the robot parked, a turret sweep of ±30° changes the vision pose by ≤ 30 mm and ≤ 2°.
- **SC-004**: After a rezero, odometry equals the vision pose (≤ 1 mm, ≤ 0.1°) on the next loop.
- **SC-005**: Vision solve time per frame ≤ 1 ms on the Control Hub (logged in `Vision_Frame`).
- **SC-006**: Changing a tag pose needs only a new `.fmap` file, no Java edit.

## Assumptions

- Pipeline 0 stays (AprilTag 36h11, 82.5 mm size set on the Limelight, no ID filter, camera pose all zero). No MegaTag.
- The Limelight's target-space axes relate to the field map's tag axes by one fixed permutation (`AXES_TARGET_TO_TAG`). It affects heading and the camera-height sanity line only, not UP/DOWN or the Hive vote, and the first robot run confirms it.
- Camera pitch 35° and roll 0 are close enough for the yaw bearing; the screen shows the measured pitch to confirm.
- The turret has no encoder; its commanded angle is used and every gate requires the turret still.
- Odometry (`OctoQuadOdo`) integrates heading changes onto the stored pose, so overwriting θ sticks.
- `TeleOpRed`'s GP2 controls and `ShootAllAction`'s post-shot rezero stay as entry points.
