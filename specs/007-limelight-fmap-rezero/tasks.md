# Tasks: Limelight rezero from bundled field maps

**Input**: Design documents from `specs/007-limelight-fmap-rezero/`
**Prerequisites**: plan.md, spec.md, research.md, data-model.md, contracts/test-opmode-screen-and-logs.md, quickstart.md

**Tests**: Requested. The spec's independent tests and SC-001 are laptop JUnit tests, and the team works red → green. Write each story's tests first and watch them fail.

**Paths**: `MAIN` = `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics`, `TEST` = `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/kalipsorobotics`. Run tests with `rtk ./gradlew :TeamCode:testDebugUnitTest --tests '<Class>'`. Never edit Gradle; never commit (Darren owns git).

## Format: `[ID] [P?] [Story] Description`

---

## Phase 1: Setup

- [X] T001 Copy `~/Downloads/biobuzz_{start,red_tipped,blue_tipped,both_tipped}.fmap` into `TeamCode/src/main/resources/fieldmaps/` unchanged (research R1)
- [X] T002 [P] Add `Position inverse()` (the frame inverse: `-R(-θ)·(x,y)`, `-θ`, wrapped) to `MAIN/math/Position.java`, with a test in `TEST/math/PositionInverseTest.java` that `p.inverse().toNewFrame(p)` and `p.toNewFrame(p.inverse())` both give (0, 0, 0) within 1e-9 for a few poses, θ ±170° included
- [X] T003 [P] Add the new constants from data-model.md `Config` (`AXES_TARGET_TO_TAG`, `REZERO_WINDOW_MS`, `REZERO_MIN_SAMPLES`, `REZERO_MAX_SPREAD_MM`, `REZERO_MAX_SPREAD_DEG`, `REZERO_MAX_SPEED_MM_S`, `REZERO_MAX_TURN_DEG_S`, `REZERO_HEADING_AFTER_SHOT`) to `MAIN/decode/configs/AprilTagConfig.java`. In the same file:
  - lower `MAX_HEADING_FIX_DEG` from 20 to 5 (TODO-measure, research R7);
  - add `cellTagHeightMm(boolean up)`, the z part of `tagFieldXYZ`'s CAD formula (data-model.md `Config`), for the Hive vote.

  Don't remove the old constants yet (T027).

---

## Phase 2: Foundational (blocks all stories)

- [X] T004 Add camera-in-tag position `p` in metres (`double[3]`, null when unknown) to `MAIN/vision/apriltag/TagObservation.java`, keeping the existing tag-in-camera `t` mm getters. In `MAIN/vision/apriltag/LimelightAprilTagCamera.java` fill it from `getCameraPoseTargetSpace().getPosition()`. Other constructors (`fromOpenCvPose`) pass null. Read positions only, never `getOrientation()` (FR-005)

**Checkpoint**: compiles; existing tests unchanged.

---

## Phase 3: User Story 1: each tag says where the robot is, from the field maps (P1) 🎯 MVP

**Goal**: `FieldMap` + `TagLocalizer` + `VisionWindow` turn Limelight observations into per-tag robot poses (x, y, θ) and a median vision pose.
**Independent Test**: `FieldMapTest`, `TagLocalizerTest` and `VisionWindowTest` pass on the laptop. The round trip comes back within 1 mm / 0.1° (SC-001).

### Tests for User Story 1 (write first, see them fail)

- [X] T005 [P] [US1] `TEST/vision/FieldMapTest.java`:
  - every id 30–45 has exactly 2 `TagPose` (data-model.md `FieldMap.poses`) and UP is higher;
  - `tagSizeMm` = 82.55 (data-model.md `FieldMap.tagSizeMm`);
  - converted UP/DOWN positions equal the expectations now in `TEST/vision/AprilTagConfigTest.java` lines 65–84 (move them here);
  - a temporary loop compares all 32 poses against `AprilTagConfig.tagFieldXYZ` within 0.5 mm for RED **and** BLUE (deleted in T027);
  - every pose's z equals `AprilTagConfig.cellTagHeightMm(up)` within 1 mm;
  - a missing resource makes `tryLoad()` return null with `loadError` naming the file, and doesn't throw.
- [X] T006 [P] [US1] `TEST/vision/TagLocalizerTest.java`:
  - a helper `synthesize(robotPose, turretRad, TagPose, alliance)` builds `p` and `t` by running the chain forwards (R4/R5);
  - round trip over every tag × both candidates × turret −90°..+90° (step 30°) × RED/BLUE gives the robot pose within 1 mm and 0.1° (SC-001);
  - the other candidate is never chosen;
  - a camera height off by 200 mm → `BETWEEN` (data-model.md `TagFix.status`);
  - id 24 → `UNKNOWN_ID`;
  - an opponent tag gives a pose with `ours=false`;
  - choosing between UP and DOWN uses only `t` (a wrong `AXES_TARGET_TO_TAG` still gives the right `status`);
  - **perturbation**: at 1.5 m, rotate `p` by 3° and scale `t` by 1%, then print and assert the errors (research R4b): the R4b x/y (`tagField − R(θ)·tagInRobot`, with the true θ) ≤ 30 mm; the `p`-based x/y error is just reported.
- [X] T007 [P] [US1] `TEST/vision/VisionWindowTest.java`:
  - one flipped sample among 8 doesn't move the median more than 1 mm;
  - spread equals the farthest sample;
  - samples older than `REZERO_WINDOW_MS` drop out;
  - θ near ±180° takes its median correctly;
  - the 65th sample overwrites the oldest (data-model.md `VisionWindow.theta`, `VisionWindow.nanos`: 64 slots);
  - two-pass median (data-model.md `VisionPose.pose`): x/y comes from `tagField − R(θ_median)·tagInRobot`, and `poseP` is the single-pass value;
  - `offer(fix, nanos, robotStill=false, …)` clears the window and adds nothing; with `turretStill=false` it adds nothing.

### Implementation for User Story 1

- [X] T008 [US1] Create `MAIN/vision/apriltag/FieldMap.java`:
  - `tryLoad()` with Gson from the class loader (`DecideParams.load` is the pattern), dedupe per id by position (more than 1 mm counts as distinct), check 2 per id and the size. On any failure return null and set `loadError` (research R1, R2, FR-015);
  - store `pos`/`rot` in fmap metres (data-model.md `TagPose.pos`, `TagPose.rot`), with no conversion at load (R3);
  - `candidates(id)`;
  - cache the result, so parsing happens once per app run.
- [X] T009 [US1] In `FieldMap.java` add step A, `solveCamera(TagPose, double[] p, double[] tMm, AllianceColor)`:
  - `AXES_TARGET_TO_TAG·p` → `camInField = pos + rot·p_tag`;
  - `camZMm` (sanity readout only, data-model.md `TagFix.camZMm`), approximate `camPitchDeg`, and yaw from the two bearings using the levelled `t` (`forward = t.z·cos35 + t.y·sin35`, `right = t.x`);
  - convert to our frame (`C + 1000·y`, `C + 1000·x`, `π/2 − yaw`), then apply the BLUE 180° rotation (R3, R4);
  - no allocation beyond the returned values.
- [X] T010 [US1] Create `MAIN/vision/apriltag/TagLocalizer.java`:
  - `static TagFix solve(FieldMap, TagObservation, double turretRad, AllianceColor)`:
    - **UP/DOWN from tag height**: `tagHeightMm = CAM_HEIGHT_MM + up(levelled t)`, compared with each candidate's `pos.z`, within `TAG_HEIGHT_TOLERANCE_MM` (nearest if both); neither gives `BETWEEN` (data-model.md `TagFix.status`, research R4 step 1);
    - a null `FieldMap` still fills `status` (using `cellTagHeightMm`) and leaves the poses null;
  - fill `tagFieldXY`, plus `tagInRobotXY` = levelled `t` through `cam → turret → robot` (data-model.md `TagFix.tagInRobotXY`);
  - then the chain, written as three named lines: `camInField` → `turretInField = CAM_IN_TURRET.inverse().toNewFrame(camInField)` → `robotInField = turretInRobot(turretRad).inverse().toNewFrame(turretInField)` (R5);
  - `TagFix` is a nested class with the data-model.md `TagFix` fields;
  - `ours` comes from `AprilTagConfig.ownCellOf`.
- [X] T011 [P] [US1] Create `MAIN/vision/apriltag/VisionWindow.java`:
  - a 64-slot primitive ring with the data-model.md `VisionWindow` fields;
  - `offer(TagFix, nanos, robotStill, turretStill)`: clears if the robot isn't still, adds only if both are still (FR-008);
  - `median(nowNanos)` → `VisionPose`, nested (data-model.md `VisionPose.pose`, `.poseP`, `.samples`, `.spreadMm`, `.spreadDeg`), using the two passes of research R4b;
  - `clear()`.
- [X] T012 [US1] Add a vision-pose slot to `MAIN/utilities/SharedData.java`: `setVisionPose(VisionPose, nanos)`, `getVisionPose()`, `clearVisionWindow()` request flag. Keep the old fix/offset slots until T027
- [X] T013 [US1] In `MAIN/actions/cameraVision/HiveStateDetectionAction.java`:
  - each frame, call `TagLocalizer.solve` per observation;
  - `robotStill` comes from `SharedData.peekOdometryWheelIMUVelocity()` and the `REZERO_MAX_SPEED_MM_S` / `REZERO_MAX_TURN_DEG_S` thresholds (mm/ms and rad/ms → mm/s and deg/s);
  - `window.offer(fix, nanos, robotStill, !turret.isMoving())`, then publish `median()` to `SharedData`;
  - load `FieldMap.tryLoad()` once. If it's null, still vote and publish no pose;
  - feed the **existing** Hive-vote window from our tags' `TagFix.status` (UP/DOWN vote; BETWEEN = tipping), keeping vote timing unchanged (R8, FR-013);
  - leave the old `solve()` and offset code callable until T027.
- [X] T014 [US1] Port `TEST/actions/cameraVision/HiveStateDetectionActionTest.java` to observations built by T006's `synthesize`:
  - Hive-vote cases keep their expected results;
  - `blue_opponentTagsLocalizeButSayNothingAboutOurGoal` now passes (opponent tags give poses, cast no vote).

**Checkpoint**: US1 tests green; the robot app compiles; Hive state behaves the same.

---

## Phase 4: User Story 2: rezero overwrites x, y and θ when parked (P1)

**Goal**: one pure decision with gates, and an action that applies it and survives the odometry race.
**Independent Test**: `RezeroDecisionTest` green. On the robot, quickstart step 4 shows "APPLIED", and odometry equals vision on the next loop (SC-004).

### Tests for User Story 2

- [X] T015 [P] [US2] `TEST/localization/RezeroDecisionTest.java`. One case per data-model.md `RezeroResult.reason` in gate order:
  - `ROBOT_MOVING` at 21 mm/s and at 6°/s;
  - `TURRET_MOVING`;
  - `FEW_SAMPLES` at 5;
  - `TAGS_DISAGREE` at 51 mm and at 3.1°;
  - `NO_FIELD_MAP` (null VisionPose because the maps failed to load) comes first;
  - `OK` writes x, y, θ.

  Plus heading cases (data-model.md `RezeroResult.heading`):
  - `TOO_BIG` keeps the odometry θ but writes x/y;
  - `OFF_AFTER_SHOT` when `allowHeading=false`.

### Implementation for User Story 2

- [X] T016 [US2] Create `MAIN/localization/RezeroDecision.java`: `static RezeroResult decide(VisionPose, Position odometry, double speedMmPerS, double turnDegPerS, boolean turretMoving, boolean allowHeading)`. `RezeroResult` is nested, with the data-model.md `RezeroResult` fields (R7)
- [X] T017 [US2] Rewrite `MAIN/localization/ResetOdometryToLimelight.java`:
  - constructor `(Turret turret, boolean allowHeading, String source)`;
  - read `SharedData.getVisionPose()`, convert `peekOdometryWheelIMUVelocity()` from mm/ms and rad/ms to mm/s and deg/s, then `decide`;
  - if applied, write `setOdometryWheelIMUPosition` and `setOdometryWheelPosition`;
  - on the next `update()`, if the WheelIMU pose is more than 50 mm or 2° off what was written, write it again once (`rewrites=1`), then `isDone`;
  - log `Vision_Rezero` per the contract.
- [X] T018 [US2] In `MAIN/decode/TeleOpRed.java`:
  - create `new ResetOdometryToLimelight(turret, true, "teleop")`;
  - `limelightFixText()` shows `vision − odometry` (dx, dy, dθ), the sample count, or "no tags", from `SharedData.getVisionPose()`;
  - if `FieldMap.tryLoad()` is null, show `Limelight rezero OFF: <loadError>` and keep running (FR-015).
- [X] T019 [P] [US2] In `MAIN/actions/shooter/ShootAllAction.java` create `new ResetOdometryToLimelight(turret, AprilTagConfig.REZERO_HEADING_AFTER_SHOT, "shootAll")`

**Checkpoint**: US2 tests green; TeleOp and ShootAll compile and rezero by overwriting.

---

## Phase 5: User Story 3: a test OpMode that shows the chain and says pass/fail (P2)

**Goal**: `LimelightTagPoseTest` matches `contracts/test-opmode-screen-and-logs.md` exactly.
**Independent Test**: quickstart.md section 3 on the robot; `grep KLog_Vision_` reproduces the screen numbers.

### Tests for User Story 3

- [X] T020 [P] [US3] Put the pure screen helpers (PASS/FAIL at 30 mm / 2°, sanity ✓/✗ with tolerance, `errPct` as % of range with heading as 100·tan) in `MAIN/test/cameraVision/TagPoseScreen.java`, tested in `TEST/test/cameraVision/TagPoseScreenTest.java`. Move the existing `percentOfRange_columns` assertion from `HiveStateDetectionActionTest` here

### Implementation for User Story 3

- [X] T021 [US3] Rewrite `MAIN/test/cameraVision/LimelightTagPoseTest.java` per the contract:
  - INIT: if `FieldMap.tryLoad()` is null, show `loadError` and request stop (FR-015). Alliance choice only, near-corner start;
  - `KLog.setDebug(true)`;
  - turret auto-aim on;
  - buttons A/B/LB/RB/Y only;
  - screen blocks status / RESULT / SANITY / PER TAG / legend / last rezero, using `TagPoseScreen`;
  - `Vision_Tag` per tag (with `errPct`) and `Vision_Frame` per frame (with `solveUs` timed around the per-frame solve);
  - A runs `new ResetOdometryToLimelight(turret, true, "test")` until done and shows its `RezeroResult`;
  - Y calls `SharedData.clearVisionWindow()`.
- [X] T022 [P] [US3] Adapt `MAIN/test/cameraVision/LimeLightTest.java` to `getVisionPose()` and the new `ResetOdometryToLimelight` constructor. If Darren prefers, delete it instead (it duplicates T021); ask before deleting

**Checkpoint**: all three stories done; robot run per quickstart.md is Darren's.

---

## Phase 6: Polish, hand-off, then cleanup after the robot run

- [X] T023 Search `MAIN` and `TEST` for remaining callers of:
  - `HiveStateDetectionAction.solve`, `fitHeading` and the offset window;
  - `SharedData.{set,get,clear}LimelightFix/Offset/HeadingOffset` and `getLimelightFixAgeMs`;
  - `AprilTagConfig.tagFieldXYZ`;
  - the constants `MAX_TAG_SPREAD_MM`, `HEADING_MIN_BASELINE_MM`, `MAX_FIX_AGE_MS`, `REZERO_HEADING`, `HIVE_WINDOW_MIN_FIXES`.

  Write the list into this task. Remove nothing yet.

  **Found (2026-12-20):**
  - Core, removed in T027: `HiveStateDetectionAction` (old `solve`, `fitHeading`, offset window, 15 refs), `SharedData` (fix/offset/heading-offset slots and age, 10 refs), `AprilTagConfig` (`tagFieldXYZ` x/y part plus the 5 old constants).
  - Log or telemetry only. Switch them to `getVisionPose()` or drop the field:
    - `TeleOpRed` lines 645, 695 and 776 (`getLimelightGlobalPosition` in log strings);
    - `RedAutoNearRampThirdSpike` lines 208, 247, 280 and 332 (log strings);
    - `GoalDetectionActionTest:30`, `MultiProcessorVisionTest:184`;
    - `LimeLightTest` lines 115–117 and 182 (old fix-age and offset state log).
  - Tests: `HiveStateDetectionActionTest` (old-`solve` cases, 8 refs) and `AprilTagConfigTest` (`tagFieldXYZ` cases, 13 refs).
  - Keep: `SharedData.noteOdometryJump` (also used by `ResetOdometryToPos`).
- [X] T024 Run `rtk ./gradlew :TeamCode:testDebugUnitTest`. All vision, localization and Hive tests must be green, and the failing-suite list must be no longer than the 9 known on master (sim, intake, flower, …). Compile the robot app with `rtk ./gradlew :TeamCode:compileDebugJavaWithJavac`
- [X] T025 [P] Append to `docs/robot/expected-behavior.md` (status needs-robot):
  - "SANITY camera height within 384 ±40 mm when parked 1–2 tiles from a Cell";
  - "rezero SKIPS while the robot moves > 20 mm/s";
  - "after rezero, odometry = vision on the next loop";
  - "a missing field map disables the rezero, never crashes TeleOp or auto".
- [ ] T026 Hand-off to Darren:
  - do a **full Android Studio install** (Sloth ships no resources);
  - run `specs/007-limelight-fmap-rezero/quickstart.md` section 3;
  - send `adb logcat -d | grep KLog_Vision_`.

  Then read the log: SC-002 and SC-003, `visX/visY` against `visXp/visYp`, and camera height. If the camera height is metres off, flip `AXES_TARGET_TO_TAG` (research R4) and rerun T024.
- [ ] T027 **Only after T026 passes SC-002 and SC-003 on the robot**, remove the dead code listed in T023 from:
  - `MAIN/actions/cameraVision/HiveStateDetectionAction.java`;
  - `MAIN/utilities/SharedData.java`;
  - `MAIN/decode/configs/AprilTagConfig.java` (keep `cellTagHeightMm`).

  Also delete the temporary `tagFieldXYZ` cross-check in `TEST/vision/FieldMapTest.java` and the `tagFieldXYZ` cases left in `TEST/vision/AprilTagConfigTest.java` (FR-013). Rerun T024.

---

## Dependencies & Execution Order

```
 T001 ─┐
 T002 ─┼─► T004 ─► US1 (T005-T007 tests ─► T008 ─► T009 ─► T010 ─► T011 ─► T012 ─► T013 ─► T014)
 T003 ─┘                                                                     │
                                       US2 (T015 ─► T016 ─► T017 ─► T018, T019) ◄─ needs T011, T012
                                       US3 (T020 ─► T021, T022)                 ◄─ needs US1 + T017
                                       Polish (T023 ─► T024 ─► T025 ─► T026 robot run ─► T027 cleanup)
```

- US1 blocks US2: the decision consumes `VisionPose`.
- US3 needs US1 and US2: the screen shows `TagFix` and the A button runs the rezero.
- Old code stays callable until T027, so the app compiles after every task.

## Parallel opportunities

- Setup: T002 ∥ T003.
- US1 tests: T005 ∥ T006 ∥ T007 (different files). T011 ∥ T009/T010.
- US2: T015 can be written alongside US1 implementation. T019 ∥ T018.
- US3: T020 ∥ T022.
- Polish: T025 ∥ T024. T027 waits for Darren's robot run (T026).

```
# US1 tests together:
TEST/vision/FieldMapTest.java  |  TEST/vision/TagLocalizerTest.java  |  TEST/vision/VisionWindowTest.java
```

## Implementation Strategy

1. **MVP = US1 + US2.** Per-tag poses from the bundled maps, plus the overwrite rezero, are the whole value. Stop and run the laptop tests (quickstart section 1).
2. **US3** turns the first robot run into evidence: axes, camera height, turret sweep.
3. **Polish** hands off to the robot first. The old path is removed only after the robot run passes, so there's always a proven fallback if the axes are wrong.
4. **Robot (Darren):** full install, then the quickstart run. `REZERO_HEADING_AFTER_SHOT` stays off until SC-002 and SC-003 pass.
