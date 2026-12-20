---

description: "Task list for Calibrate Odometry Pods"
---

# Tasks: Calibrate Odometry Pods

**Input**: Design documents from `specs/006-calibrate-odometry-pods/`

**Prerequisites**: [plan.md](plan.md), [spec.md](spec.md), [research.md](research.md), [data-model.md](data-model.md), [contracts/operator-controls.md](contracts/operator-controls.md), [quickstart.md](quickstart.md)

**Tests**: Required by the spec (SC-001, SC-002). Write each test first and watch it fail; a compile failure counts as red.

**Organization**: grouped by user story. US1, US2 and US3 are P1, but the flow (US1) calls the push and spin math, so the phases run US2 → US3 → US1. US4 and US5 are P2, and US6 is P3.

## Format: `[ID] [P?] [Story] Description`

## Path Conventions

- `main/` = `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics/`
- `test/` = `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/kalipsorobotics/`
- **Rules:**
  - Java 8.
  - No Gradle edits.
  - Never run the `sim` / `simdemo` packages.
  - Don't edit `localization/OctoConfig.java`.
  - Don't commit.
  - Don't start OpModes.
  - The test command for this feature is `./gradlew :TeamCode:testDebugUnitTest --tests '*.kalipsorobotics.calibration.*'`.

---

## Phase 1: Setup

- [X] T001 Run the producer gate (research R9).
  1. `grep -rn "SharedData.setPodCounts\|SharedData.setOctoImu" main/` must find a caller outside tests. If none exists, **stop and report**: spec 005 (producer) must land first. Never add a private OctoQuad read here.
  2. Record, under "Baseline" at the bottom of this file:
     - the call that starts the producer (e.g. the `OpModeUtilities.startOdometry` signature);
     - the full non-sim test result from quickstart step 3. Expect the 22 failures already recorded in spec 004.

---

## Phase 2: Foundational (blocks all stories)

- [X] T002 [P] Write `test/calibration/CalibrationMathTest.java`, covering stats and verdicts:
  - `stats` on {1, 2, 3}: mean 2, sample std 1, half-width 4.303/√3;
  - n = 1 gives std 0 and an infinite half-width;
  - the t value for df 30 and above is 2.042 (research R6);
  - `verdict`: KEEP at |current − mean| exactly equal to the half-width, CHANGE just above it, and MORE_TRIALS when n < `MIN_TRIALS` or the half-width is over target, in both percent and mm modes.
- [X] T003 Create `main/calibration/CalibrationMath.java` with all limits from data-model.md (CalibrationMath "Limits" table: `MIN_PUSH_IN` … `MIN_TRIALS`), plus `Stats`, `stats()`, `Verdict` and `verdict()`, all per data-model.md. Use a t table for df 1 to 30. No other logic yet. T002 passes.
- [X] T004 [P] Write `test/calibration/HeadingTrackerTest.java`:
  - 10 CCW turns sampled at 0.1 rad steps give total = 20π (1e-9);
  - CW gives the negative;
  - crossing ±π many times works;
  - `maxStep` reports a forced 2 rad jump;
  - `maxDeviation` reports a 3° wobble;
  - `reset` clears everything.
- [X] T005 Create `main/calibration/HeadingTracker.java` per data-model.md (HeadingTracker), using `MathFunctions.angleWrapRad`. T004 passes.

**Checkpoint**: the calibration tests pass and the build compiles.

---

## Phase 3: User Story 2: Counts per mm from long pushes (P1)

**Goal**: `evaluatePush` is correct and every gate works. **Independent test**: the push cases in CalibrationMathTest.

- [X] T006 [US2] Add the push tests to `test/calibration/CalibrationMathTest.java`, building PodCounts by hand (seq, valid = true):
  - **Clean X push:** 72 in, X +36 600 counts and X2 +36 650, Y 0, heading deviation 0. Expect cpmX = 36600/1828.8 and cpmX2 likewise (1e-9). Accepted (SC-002).
  - **Clean Y push:** accepted with cpmY.
  - **One case per reason**, each asserting its exact reason string:
    - heading deviation 2.1° gives "robot turned";
    - cross-axis travel at 3.1% gives "push not straight";
    - X and X2 1.1% apart gives "pods disagree: twist or slip";
    - a value 3.1% off `SPEC_CPM` gives "check pod or tape";
    - a negative count change gives "pod counted backwards";
    - an invalid start or end sample gives "invalid sample".
- [X] T007 [US2] Implement `evaluatePush` and `PushResult` in `main/calibration/CalibrationMath.java`, per research R1/R5 and the data-model.md limits `MAX_PUSH_HEADING_DEG`, `MAX_CROSS_AXIS_FRAC`, `MAX_X_X2_PCT`, `MAX_SPEC_PCT` and `SPEC_CPM`. Report every failing reason, not just the first. T006 passes.

---

## Phase 4: User Story 3: Scalar and track width from spins (P1)

**Goal**: `evaluateSpin` is correct and every gate works. **Independent test**: the spin cases in CalibrationMathTest.

- [X] T008 [US3] Add the spin tests to `test/calibration/CalibrationMathTest.java`:
  - **Clean 10-turn CCW spin:**
    - reported total = 20π × 1.003, current scalar 1.0204;
    - X travel +76.295 × 20π mm (track/2) and X2 the negative, converted with cpm 20.0. *(Corrected during implement: the original text used the full 152.59 per pod, which gives 2× the track under R4. The test also cross-checks `OctoConfig.spinGeometry`.)*
    - Expect n = 10, ccw true, scalar = 1.0204 × 20π / reported, and track = 152.59 (1e-6). Accepted.
  - **Clean CW spin:** signs flipped, same results with ccw false.
  - **Rejections:**
    - 10.15 turns gives "not square to the wall";
    - 4 turns gives "too few turns";
    - a max step over π/2 gives "data gap";
    - scalar 1.12 gives "scalar out of range";
    - track 90 mm gives "track width out of range";
    - pods moving the same way gives "pods not opposite: check ports".
- [X] T009 [US3] Implement `evaluateSpin` and `SpinResult` in `main/calibration/CalibrationMath.java`, per research R2 to R5 and the data-model.md limits `MIN_TURNS`, `MAX_TURN_FRAC`, `MAX_STEP_RAD`, `SCALAR_MIN`/`SCALAR_MAX` and `TRACK_MIN_MM`/`TRACK_MAX_MM`. T008 passes.

---

## Phase 5: User Story 1: Safe, predictable task flow (P1) 🎯 MVP when combined with US2 and US3

**Goal**: the state machine follows data-model.md exactly, and repeated A presses never record. **Independent test**: CalibrationFlowTest with scripted buttons and synthetic samples.

- [X] T010 [US1] Write `test/calibration/CalibrationFlowTest.java`, one test per spec User Story 1 scenario (1 to 9; scenario 10 belongs to the OpMode's edge detection, covered in T013), plus:
  - `aPressedTwentyTimesInReadyAndRunning_neverRecords`;
  - `aTwiceFastOnDistanceScreen_withoutDial_acceptsNothing`;
  - `distanceBelowMin_notAccepted`;
  - `spinBlockedUntilSettle_andCountdownRestartsOnMotion`, using `nowNanos` to advance time and a turn rate above `STILL_RAD_S`;
  - `noValidSample_aDoesNotStart`;
  - `repeatedSeqIgnored_invalidCounted`;
  - `yWithNoTrials_noChange`;
  - `bInMenuIsNoop`.

  Drive full clean push and spin trials through the flow and assert the recorded values equal `evaluatePush`/`evaluateSpin`.
- [X] T011 [US1] Create `main/calibration/CalibrationFlow.java`:
  - states, transitions and session per data-model.md (CalibrationFlow);
  - `HeadingTracker` used during RUNNING;
  - separate CW and CCW scalar lists;
  - push mm for the track width taken from this session's ready cpm results, otherwise the OctoConfig values, with the source exposed (FR-013).

  No hardware types except the spec 004 `RawSensors` samples. T010 passes.
- [X] T012 [P] [US1] Write `test/calibration/CalibrationScreenTest.java` for the menu, READY (procedure text from contracts/operator-controls.md), RUNNING, ENTER_DISTANCE and RESULT:
  - each screen contains its key values;
  - the gamepad drawing labels exactly the active buttons per data-model.md transitions: e.g. MENU shows dpad up/down and A only (*corrected during implement: B does nothing in MENU, so FR-004 says it is not labelled*); ENTER_DISTANCE shows dpad, A and B; RESULT shows A, B and Y.
- [X] T013 [US1] Create `main/calibration/CalibrationScreen.java` (T012 passes), then `main/calibration/CalibrateOdometryPods.java`:
  - `@TeleOp(name = "Calibrate Odometry Pods", group = "Calibration")`, as a LinearOpMode;
  - init starts the producer with the call recorded in T001;
  - each loop does `flow.onSample(SharedData.getPodCounts(), SharedData.getOctoImu(), System.nanoTime())`, maps `gamepad1.aWasPressed()` etc. to `Button`, and renders `CalibrationScreen` to telemetry;
  - it drains log rows to a `KFileWriter("CalibrateOdometryPods", …)` and closes the writer on stop.

  It doesn't read the OctoQuad directly (FR-001) and doesn't call any board setter (FR-002). Verify both with `grep -n "OctoQuad\|hardwareMap" main/calibration/CalibrateOdometryPods.java`: hardwareMap only reaches the producer start.

**Checkpoint**: the calibration tests pass, the build compiles, and the OpMode is ready for the robot (US2 + US3 + US1 = MVP).

---

## Phase 6: User Story 4: Sign and wiring check (P2)

- [X] T014 [P] [US4] Write `test/calibration/SignCheckTest.java`:
  - a correct forward push, left turn and left slide each latch OK;
  - with X, X2 and Y each reversed, and the IMU reversed, each latches REVERSED naming `INVERT_X`, `INVERT_X2`, `INVERT_Y` or the IMU;
  - a twist during a forward push (|heading| ≥ 10°) doesn't latch FORWARD;
  - latches survive rezero;
  - `anyReversed()`.
- [X] T015 [US4] Create `main/calibration/SignCheck.java` per research R7 and data-model.md (SignCheck). Wire it into `CalibrationFlow` (the SIGNS task) and `CalibrationScreen` (SIGNS screen, plus the menu warning when `anyReversed()`). Add flow tests for SIGNS to `CalibrationFlowTest`. All pass.

---

## Phase 7: User Story 5: Summary ready to paste (P2)

- [X] T016 [US5] Add tests to `CalibrationFlowTest` and `CalibrationScreenTest`:
  - the summary line format exactly matches data-model.md ("Summary line format"), with the date injected;
  - fewer than 3 trials, or a half-width over target, gives MORE TRIALS and no paste line;
  - the scalar needs both directions and equals the mean of the CW mean and the CCW mean;
  - one log row per evaluated trial, accepted or rejected, with reasons and raw counts.
- [X] T017 [US5] Implement the summary and log rows in `main/calibration/CalibrationFlow.java` and the SUMMARY screen in `main/calibration/CalibrationScreen.java`. The OpMode writes the summary to the log on stop. T016 passes.

---

## Phase 8: Polish & validation

- [X] T018 Run quickstart desk steps 1 to 4. Record the results under "Baseline" as "After": the new tests all pass, and the non-sim failures are the same 22 as before.
- [X] T019 Hand off to Darren:
  - the diff summary, uncommitted;
  - the robot procedure from quickstart "Robot";
  - a reminder that retirement (T020) waits for his run.

---

## Phase 9: User Story 6: Retire the old programs (P3), BLOCKED until Darren's robot run

- [ ] T020 [US6] (waiting on Darren's robot run) Do this only after Darren reports a run with agreeing values (FR-020, SC-004).
  1. Grep `main/` and `test/` for `OctoTune`, `OctoGroundTruthCpm`, `OctoGroundTruthSpin` and `OctoStartup`.
  2. Delete the four files in `main/test/octoquad/`.
  3. Fix any code references by moving needed constants into `calibration/`.
  4. Report the OctoConfig comment references to Darren without editing them.
  5. Run quickstart desk step 3: no new failures.

---

## Dependencies & Execution Order

- **T001 gates everything.** If the producer is missing, stop.
- **Phase 2:** T002 → T003 and T004 → T005 are two independent pairs. They can run in parallel, but T003 and T005 are different files, so they never conflict.
- **US2** (T006 → T007) and **US3** (T008 → T009) both edit `CalibrationMath.java` and its test, so run them one after the other.
- **US1** needs US2 and US3: T010 → T011, then T012 → T013 (T012 can be written while T011 is in progress).
- **US4** (T014 → T015) and **US5** (T016 → T017) need US1. Both edit `CalibrationFlow` and `CalibrationScreen`, so run them one after the other.
- **T018 → T019**, then **T020** only after Darren's robot run.

## Parallel Opportunities

- T002 with T004;
- T012 with T011;
- T014 with T016's test writing.

Everything else touches shared files.

## Implementation Strategy

1. **MVP = Phases 1 to 5.** The flow plus counts per mm, scalar and track width give a complete measuring tool Darren can run.
2. Add SIGNS (US4), then the paste-ready summary (US5).
3. Hand off at T019. Retirement (T020) is a separate step after the robot session.

## Baseline

**Before (T001, 2026-12-19):**
- Producer gate passes: `localization/OctoQuadOdo.java:174-175` calls `SharedData.setPodCounts` / `setOctoImu` (spec 005).
- Producer start: `OpModeUtilities.startOdometry(OpModeUtilities, ExecutorService, DriveTrain, IMUModule, Position)`. A non-null start gives a fresh OctoQuadOdo; the OctoQuad branch never uses `driveTrain`, and the hub IMU module is only read when `OdometryConfig.PUBLISH_HUB_IMU` is on. It publishes only after Start (`opModeIsActive()`).
- Non-sim tests: reused spec 005's final run (no code changed since): 400 tests, 22 failures in the same 8 classes as spec 004, 1 skipped.

**After (T018, 2026-12-19):**
- Calibration tests: CalibrationMathTest 30, HeadingTrackerTest 6, SignCheckTest 9, CalibrationFlowTest 25, CalibrationScreenTest 40 (15 own + the 25 flow tests it inherits for its helpers). All pass.
- Non-sim suite including `*.calibration.*`: 510 tests, 22 failures in the same 8 classes as before (FlowerMechInterlock 7, DriveDirectionIntakeController 8, IntakeActions 2, TurretAutoAlign, MotorPowerRPSDataCollector, HiveTagLocalizer, PathPlanningPickupDemo, RobotFootprint 1 each), 1 skipped. No sim test ran.
- Compile: `:TeamCode:compileDebugJavaWithJavac` OK.
- FR-001/FR-002 grep: `CalibrateOdometryPods` touches `hardwareMap` only via `OpModeUtilities` (producer start, log file); no OctoQuad reads, no board or OctoConfig writes.

**Deviations recorded during implement:**
- T008 clean-spin input corrected to track/2 per pod (see T008).
- T012 MENU drawing labels only up/down and A (B is a no-op there).
- Test order: CalibrationMath and HeadingTracker were red-then-green as planned. CalibrationFlowTest was written before CalibrationFlow, but both were compiled together, so there was no separate red run (the first run had 1 real failure, the data-gap ordering, fixed in CalibrationMath). CalibrationScreen was written before its test. SignCheck was built together with the flow, because the flow's SIGNS task calls it.
- SPIN procedure reordered after review: square against the wall first, then settle, then A. Settling first and then squaring would restart the countdown.
- Flow skips samples whose pods and IMU seq differ, and the seq-0 EMPTY sentinel (neither is counted as invalid). The OpMode re-reads up to 3 times for a matching pair (spec 004 rule).
- The OpMode starts the producer with `startOdometry(ou, exec, null, null, new Position(0, 0, 0))`: no DriveTrain (motors untouched for hand pushing), refuses to run when `USE_OCTOQUAD` is false, MONOSPACE telemetry, `exec.shutdownNow()` and the summary write in `finally`, log flushed after every trial.
- Track width is re-computed from each spin's stored counts with the current mm source, so it switches to this session's counts per mm once those are ready (FR-013).
- Summary paste values carry the Java `f` suffix (OctoConfig fields are floats).

- 2026-12-19 (after T019, at Darren's request): push distance is now a clean 48 in preset (2 tiles) that A accepts directly and that resets each trial. The "must dial each trial" gate (old FR-007) is removed, and the double-A test now asserts exactly one record. SIGNS stays rough.
- 2026-12-19 16:40: Darren set DEFAULT_DISTANCE_IN to 72 (3 tiles); screen text, tests and docs follow. Minimum stays 48 in.

## Phase 9: FLIP task (added 2026-12-19 at Darren's request: TCP offsets)

- [X] T021 [US7] Flip math + tests: `CalibrationMath.evaluateFlip` with a forward-model test (known pod position, wrong offset, simulated 180° turn in board frame), zero-correction test, and gate tests (FR-021, FR-022)
- [X] T022 [US7] Flow: FLIP task, OctoLocalizer sample input, baseline, evaluate on B, undo, values/measured/summary for TCP_OFFSET_MM_X/Y with the track/2 note (FR-003, FR-024)
- [X] T023 [US7] Screen + OpMode: FLIP procedure (floor turn, SPIN first), running/result lines, menu row; OpMode reads the seq-matched triple (FR-001, FR-023)
- [X] T024 Run the calibration tests + app compile (129 pass, compile OK)
