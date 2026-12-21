# Tasks: Odometry Comparer

**Input**: Design documents from `specs/008-odometry-comparer/`
**Prerequisites**: plan.md, spec.md, research.md, data-model.md, contracts/output-format.md, quickstart.md

**Tests**: Requested. Spec SC-005 and SC-006 are laptop JUnit tests, and the team works red → green. Write each story's tests first and watch them fail.

**Paths**: `MAIN` = `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics`, `TEST` = `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/kalipsorobotics`. Run tests with `rtk ./gradlew :TeamCode:testDebugUnitTest --tests '<Class>'`. Never edit Gradle; never commit (Darren owns git).

## Format: `[ID] [P?] [Story] Description`

---

## Phase 1: Setup

- [X] T001 Run `rtk ./gradlew :TeamCode:testDebugUnitTest` on the untouched tree and record which tests already fail. Later failures are then judged against this baseline. No code change.

---

## Phase 2: Foundational: the math core (blocks all stories)

**Goal**: `OdometryComparer`'s pure math (data-model.md `Track`, `Headings`, `Snapshot`; research R1–R4), with no file, logcat or hardware.

- [X] T002 Write `TEST/localization/OdometryComparerTest.java` (red). It feeds sequences of `RawSensors.PodCounts`, `OctoImu` and `HubImu` built with their public constructors into a comparer made with a package-private constructor that takes no `OpModeUtilities` and opens no file. Cases:
  - **straight push:** both X pods +1000 mm in counts gives WHEEL/WHEEL_HUB/WHEEL_OCTO x ≈ +1000 along the start heading, and pod heading change ≈ 0;
  - **pure spin:** X pods ±(T/2)·π/2 mm gives pod heading +90° (CW), and translation stays within 1 mm of the TCP-consistent result;
  - **constant arc:** checked against a closed-form arc;
  - **seed (R4):** first valid sample with counts in the hundreds of thousands gives every pose = start pose exactly;
  - **invalid:** a `valid=false` board sample is not integrated, and the next valid one integrates from the last valid one;
  - **hub held:** a `HubImu` invalid sample or `EMPTY` leaves the hub heading unchanged;
  - **signs (R1):** octo heading = `sign·headingRad`, hub = `−yaw` with deltas divided by 1.032, pod = `(L−R)/T`; a ±180° hub wrap produces no jump;
  - **legacy agreement (SC-005):** the test file holds a frozen copy of `CompareOdometryTest.LegacyOdometry.update` with `usedWheel` forced false (cite it in a comment). Random small deltas over 2000 steps agree with WHEEL_HUB to 1e-9 when given the same dθ.
- [X] T003 Create `MAIN/localization/OdometryComparer.java` with:
  - nested `Track` (data-model.md `Track.x/y/theta`, `Track.prev*MM`; research R3 formula, no fallback);
  - heading accumulators (data-model.md `Headings.octo/hub/pod`);
  - immutable `Snapshot` (data-model.md `Snapshot.*`, including `spreadMM` and `spreadHeadRad`);
  - `update(...)` and `reset(...)` per contracts/output-format.md, with seeding and state transitions per data-model.md;
  - `HUB_IMU_HEADING_SCALAR = 1.032` as `static final`, with the provenance comment moved from `CompareOdometryTest`;
  - a package-private constructor with no file, for tests.
  T002 should then pass.

**Checkpoint**: `OdometryComparerTest` green; nothing calls the comparer yet; robot behavior unchanged.

---

## Phase 3: User Story 2: every opted-in run logs drift over time (P1)

**Goal**: any OpMode passing `compare=true` gets `RobotLogs/OdoCompare_<time>.csv` plus `OdoCompare` logcat lines.

**Independent test**: start any OpMode with `startOdometry(..., start, true)` and drive for 1 min. The pulled file has a header, T rows and E rows, and logcat shows about 10 lines/s.

- [X] T004 [US2] Add tests to `TEST/localization/OdometryComparerTest.java` (red):
  - `appendTickRow(StringBuilder, Snapshot, raw...)` and `appendEventRow(...)` produce exactly the column order in contracts/output-format.md, with the column count equal to the header's;
  - `matchPoseChanged` writes an `E,...,match_reset` row and leaves every track and heading untouched;
  - `mark("TRIAL", truth)` errors equal snapshot minus truth, with θ wrapped;
  - `OdometryComparer.samePose(a, b)` is true within 1e-9 and false otherwise.
- [X] T005 [US2] Add the output side to `MAIN/localization/OdometryComparer.java`:
  - public constructor `(OpModeUtilities, Position start)` opens `KFileWriter("OdoCompare", ...)`. On failure it does not throw, sets `fileOk=false` and logs once;
  - `#` header lines and the column line (contracts/output-format.md);
  - tick and event rows from one reused `StringBuilder`, with no `String.format`;
  - flush every 50 rows;
  - `android.util.Log.i("OdoCompare", ...)` tick lines at most every `LOGCAT_PERIOD_MS = 100`, events always, gated by `static final boolean LOGCAT = true` and **not** by KLog (FR-018);
  - `matchPoseChanged`, `mark`, `close`, `samePose`;
  - `synchronized` on `update`, `matchPoseChanged`, `reset`, `mark`, `close` (research R5).
  T004 should then pass.
- [X] T006 [US2] Wire into `MAIN/localization/OctoQuadOdo.java`:
  - fields `OdometryComparer comparer` and `Position lastWritten`, plus `setComparer(OdometryComparer)`;
  - in `updateAll`, after reading `prev`: if `comparer != null && lastWritten != null && !samePose(prev, lastWritten)`, call `comparer.matchPoseChanged(prev)` (research R6);
  - record `lastWritten = pos` after `setOdometryWheelIMUPosition`;
  - after `publishHub()` (on both the valid and invalid-board paths), call `comparer.update(SharedData.getPodCounts(), getOctoImu(), getHubImu(), boardPose.x, boardPose.y, pos-or-prev, intervalMs, readMs)` when non-null;
  - `publishHub()` reads the hub when `hubImu != null` instead of checking `OdometryConfig.PUBLISH_HUB_IMU`.
- [X] T007 [US2] In `MAIN/utilities/OpModeUtilities.java`:
  - add `startOdometry(OpModeUtilities, ExecutorService, DriveTrain, IMUModule, Position start, boolean compare)`. The existing 5-argument method delegates with `false`;
  - on the OctoQuad path, **always** call `setComparer(compare ? new OdometryComparer(ou, fresh-or-current-match-pose) : null)` and `setHubImu(compare ? imuModule : null)`;
  - in the `finally` of `runOdometryExecutorService(ExecutorService, OctoQuadOdo)`, close the comparer if present (add `OctoQuadOdo.closeComparer()`);
  - on the legacy `Odometry` path with `compare=true`, log once that the comparison needs the OctoQuad, and continue.
  Update the javadoc.

**Checkpoint**: an opted-in OpMode writes the file and logcat; T002/T004 green.

---

## Phase 4: User Story 3: match OpModes untouched (P1)

**Goal**: opted-out ticks do no hub read, no comparer math and no comparer I/O, and the opt-in can't carry over.

**Independent test**: TeleOpRed after a `CompareOdometryTest` run (no reboot) produces no `OdoCompare` file or lines, and its tick interval matches the baseline.

- [X] T008 [US3] Delete `PUBLISH_HUB_IMU` from `MAIN/localization/OdometryConfig.java`. Fix the comment references in `MAIN/utilities/OpModeUtilities.java` (startOdometry javadoc) and `MAIN/calibration/CalibrateOdometryPods.java:54` so they say the hub is read only when the OpMode opts into the comparison. Run `rtk grep -rn PUBLISH_HUB_IMU TeamCode` and expect no hits.
- [X] T009 [US3] Confirm (by reading the code) that every one of the about 20 existing `startOdometry(...)` callers still compiles through the 5-argument method, so `compare=false`, and that none of TeleOpRed or the autos (`decode/`, `biobuzz/`) passes `true`. Record the result in a comment on the `startOdometry` overload in `MAIN/utilities/OpModeUtilities.java`.

**Checkpoint**: full `testDebugUnitTest` green except T001's baseline failures; build compiles.

---

## Phase 5: User Story 1: score a test lap for every method at once (P1)

**Goal**: `CompareOdometryTest` rebuilt on the comparer (research R8).

**Independent test**: one lap gives a TRIAL row with errors for all 5 poses and 3 headings.

- [X] T010 [US1] Rewrite `MAIN/test/octoquad/CompareOdometryTest.java`:
  - **startup and wiring:** start odometry with `OpModeUtilities.startOdometry(ou, executor, driveTrain, imuModule, START, true)`; keep `DriveAction` gamepad1 driving and the intake/speed controls; get the comparer from `OctoQuadOdo`;
  - **still gate:** from `SharedData.getOctoLocalizer()` (vx, vy) and `SharedData.getOctoImu().turnRateRadS`, with the existing `OdometryPathFlow.STILL_MM_S` and `CalibrationMath.STILL_RAD_S`;
  - **buttons:** B is `comparer.reset(START)` plus `SharedData.setOdometryWheelIMUPosition(START)`; A is `comparer.mark("TRIAL", START)`; X is `comparer.mark("CHECK", CHECK pose)`; refused presses show on screen;
  - **telemetry:** the 3 headings in degrees, the 4 comparison poses plus MATCH, `spreadMM`, `spreadHeadRad`, `fileOk`, and the last TRIAL/CHECK errors;
  - **delete:** the direct board reads, software count offsets, `LegacyOdometry`, hub freeze detector, hub accumulation, and its own `KFileWriter` CSV;
  - **keep:** the `OdometryPathSummary.csv` FREEFORM append, if it can be fed from the snapshot (closure = WHEEL_OCTO or BOARD error, whichever it used before: check); otherwise drop it and say so in the class javadoc;
  - **docs:** update the class javadoc to describe the new protocol and the file name.

**Checkpoint**: builds. Robot steps 2–4 of `quickstart.md` are ready for Darren.

---

## Phase 6: Polish and validation

- [X] T011 Run `rtk ./gradlew :TeamCode:testDebugUnitTest` and `rtk ./gradlew :TeamCode:compileDebugJavaWithJavac` (or the project's usual compile task). Both should be green apart from the T001 baseline.
- [X] T012 [P] Run `rtk grep -rn "LegacyOdometry\|HUB_IMU_HEADING_SCALAR\|PUBLISH_HUB_IMU" TeamCode/src/main`. Expect only `OdometryComparer` hits, then remove any stale reference.
- [ ] T013 Robot validation by Darren, following `quickstart.md` steps 1–5:
  - TeleOp baseline;
  - sign check (all three headings +90° on a CW hand turn);
  - lap TRIAL;
  - optional CHECK;
  - cost from `interval_ms`/`read_ms`.
  If any heading has the wrong sign, fix only the conversion in `OdometryComparer` (R1) and re-run step 2.

---

## Dependencies

```
T001 ─► T002 ─► T003 ─► T004 ─► T005 ─► T006 ─► T007 ─┬─► T008 ─► T009
                                                       └─► T010
T008, T009, T010 ─► T011 ─► T012 ─► T013 (robot)
```

- US2 (T004–T007) blocks US1 (T010), because the test OpMode needs the wiring.
- US3 (T008–T009) only needs T006–T007. It is independent of US1, so T008 and T010 can run in parallel (different files).

## Parallel opportunities

- T008 (`OdometryConfig`, `CalibrateOdometryPods`) runs in parallel with T010 (`CompareOdometryTest`).
- T012 runs in parallel with the robot prep for T013.
- All other tasks are sequential: they touch `OdometryComparer.java`, `OctoQuadOdo.java` or `OpModeUtilities.java` in turn.

## Implementation strategy

- **MVP = Phases 2 + 3 (T002–T007).** Any test OpMode can opt in and get the file, which already answers "how do the methods drift apart" without ground truth.
- **Then US3** (match safety, small).
- **Then US1** (the scored lap).
- **Robot time is only needed once, at T013.**
