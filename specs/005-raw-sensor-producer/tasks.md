---

description: "Task list for Raw Sensor Producer"
---

# Tasks: Raw Sensor Producer

**Input**: Design documents from `specs/005-raw-sensor-producer/`

**Prerequisites**: [plan.md](plan.md), [spec.md](spec.md), [research.md](research.md), [quickstart.md](quickstart.md)

**Tests**: Required (FR-007, SC-001). Write each test first and watch it fail; a compile failure counts as red.

**Organization**: grouped by user story. US1 and US2 are P1, US3 and US4 are P2, and US5 is P3. US3 (read cost) is a robot step only, so its only desk task is keeping the meter.

## Path Conventions

- `main/` = `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics/`
- `test/` = `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/kalipsorobotics/`
- **Rules:**
  - Java 8.
  - No Gradle edits.
  - Don't edit `localization/OctoConfig.java`.
  - Never run `sim` / `simdemo`.
  - Don't commit.
  - Don't start OpModes.

---

## Phase 1: Setup

- [X] T001 Record the baseline under "Baseline" at the bottom of this file:
  - compile result;
  - `SharedDataRawSensorsTest` result;
  - full non-sim test result (expect the 22 failures recorded in spec 004).

---

## Phase 2: User Story 1 - Every odometry read publishes the board's raw facts (P1) 🎯 MVP

**Goal**: each tick after Start publishes PodCounts, OctoImu and OctoLocalizer with one shared seq, valid or not.

**Independent Test**: `RawSensorsFromBoardTest` passes, and the spec 006 producer gate grep finds `OctoQuadOdo`.

- [X] T002 [US1] Write `test/localization/RawSensorsFromBoardTest.java`, red first:
  - a good read maps counts by `OctoConfig.CH_X/CH_Y/CH_X2` (put distinct values in all 8 positions so a wrong port fails);
  - heading, turn rate, pos and vel are copied unchanged (float→double; short→int, including negative shorts);
  - the given seq and tNanos land on all three samples;
  - encoder CRC bad → PodCounts invalid while the localizer samples are valid;
  - localizer CRC bad → both localizer samples invalid while PodCounts is valid;
  - status `WARMING_UP_IMU` with CRC ok → localizer samples invalid, status copied;
  - null status → `NOT_INITIALIZED`, invalid;
  - `HubImu.of` with finite values → valid; with NaN or infinite values → invalid (research R2, R6).
- [X] T003 [US1] In `main/localization/RawSensors.java`, add `PodCounts.from`, `OctoImu.from`, `OctoLocalizer.from` and `HubImu.of` per research R1–R3. Update each class's Javadoc to point at its factory. T002 passes.
- [X] T004 [US1] In `main/localization/OctoQuadOdo.java`:
  - add a `private final OctoQuad.EncoderDataBlock encoderData` field;
  - in `readBoard()`, use `board.readLocalizerDataAndAllEncoderData(localizerData, encoderData)`; its return value and pose/unhealthy logic don't change;
  - add a `private long rawSeq` field and `private void publishBoard(long tNanos)` that builds the three samples via the factories and then sets all three (research R4, R5);
  - in `updateAll()`, call `publishBoard(sampleNanos)` right after `readBoard()` and before the invalid early return, so invalid reads publish too;
  - the constructor's `readBoard()` does not publish;
  - no pose-math line changes.

**Checkpoint**: compile passes; T002 passes; grep `SharedData.setPodCounts` finds `OctoQuadOdo`.

---

## Phase 3: User Story 2 - Each OpMode starts with clean raw slots (P1)

**Goal**: the raw reset is the first statement of `startOdometry`.

**Independent Test**: reading `startOdometry` shows `SharedData.resetRawSensors()` as its first statement, before both `setInstanceNull` and `getInstance`.

- [X] T005 [US2] In `main/utilities/OpModeUtilities.java`, make `SharedData.resetRawSensors();` the first line of `startOdometry`. Add one line to the Javadoc: raw slots reset every start, fresh or reuse (FR-008). Update the `resetRawSensors()` Javadoc in `main/utilities/SharedData.java` to say it is now called from `startOdometry`.

---

## Phase 4: User Story 3 - The extra read cost is measured (P2)

**Goal**: keep the meter (`Tick.readMs`, `Tick.intervalMs`). Darren runs the comparison.

- [X] T006 [US3] Confirm that `Tick.readMs` still covers only the board read (the combined read, after T004) and not the hub read. If the hub read is added in T008, it must sit after the `readMs` measurement. Write this in a comment on `readMs`.

---

## Phase 5: User Story 4 - Hub gyro published when switched on (P2)

**Goal**: `OdometryConfig.PUBLISH_HUB_IMU` (default false) makes the odometry thread publish HubImu.

**Independent Test**: with the switch off, `OctoQuadOdo` never calls the hub IMU (code read); T002's `HubImu.of` cases pass.

- [X] T007 [P] [US4] In `main/localization/OdometryConfig.java`, add `public static boolean PUBLISH_HUB_IMU = false;` with a one-line Javadoc: reads the hub gyro on the odometry thread each tick into `SharedData.getHubImu()`; off by default; costs an extra I2C read; spec 005.
- [X] T008 [US4] Hub read:
  - In `main/localization/OctoQuadOdo.java`:
    - add a `private volatile IMUModule hubImu` field and a `setHubImu(IMUModule)` setter;
    - add a `private long hubSeq` field;
    - add `publishHub()`: if the switch is off or `hubImu == null`, return. If it's null with the switch on, log once. Otherwise take `t = System.nanoTime()`, read yaw and yaw rate (research R6) inside try/catch, and set `SharedData.setHubImu(HubImu.of(++hubSeq, t, yaw, rate))`. On an exception, publish `HubImu.of(++hubSeq, t, NaN, NaN)` (invalid) and log it.
    - call `publishHub()` at the end of `updateAll()` on both the valid and the invalid board path, after `readMs` is measured.
  - In `main/utilities/OpModeUtilities.java` `startOdometry`, call `setHubImu(imuModule)` on the `OctoQuadOdo` instance before submitting it.

---

## Phase 6: User Story 5 - Each board fact has one home (P3)

**Goal**: remove the duplicate board copies (research R8).

**Independent Test**: `grep -n "setRawIMU\|boardX\|boardThetaRad" main/localization/OctoQuadOdo.java` finds nothing; `PositionHistory` and `Odometry` are unchanged.

- [X] T009 [US5] In `main/localization/OctoQuadOdo.java`:
  - delete the `wheelIMUPositionHistory.setRawIMU(prevBoardThetaRad)` line;
  - remove `boardX`, `boardY` and `boardThetaRad` from `Tick` (fields, constructor and the `new Tick(...)` call);
  - update the `Tick` Javadoc to say the board facts are in the SharedData raw slots.
- [X] T010 [US5] In `main/test/octoquad/OctoQuadSharedDataTest.java`:
  - replace the `tick.boardX/boardY/boardThetaRad` CSV values with `SharedData.getOctoLocalizer().xMm/yMm` and `Math.toDegrees(SharedData.getOctoImu().headingRad)`;
  - read pod counts and localizer with the spec 004 seq-match rule (re-read up to 3 times until `seq` matches) and add `rawSeq` and `podSeq` columns;
  - rename the CSV header columns to `boardRawX_mm, boardRawY_mm, boardRawHeading_deg` and add `rawSeq, podSeq`, so the frame change is visible (FR-014).

---

## Phase 7: Polish

- [X] T011 Run quickstart desk steps 1–6. Record the results under "Baseline" (after). Only the 22 known non-sim failures are allowed.
- [X] T012 Review the `OctoQuadOdo` diff: no pose-math line changed (SC-006). Repoint `.specify/feature.json` to `specs/006-calibrate-odometry-pods`. Hand Darren the robot steps from quickstart, including taking the baseline **before** deploying.

---

## Dependencies

- T001 comes first.
- US1: T002 → T003 → T004.
- US2: T005 depends only on T001.
- US3: T006 comes after T004.
- US4: T007 is [P] with T002; T008 comes after T003, T004 and T007.
- US5: T009 comes after T004 (same file, sequential with T008); T010 comes after T009.
- Polish comes last.

## Implementation Strategy

The MVP is US1 plus US2 (T001–T005). With those, spec 006's gate opens. US4 and US5 follow in the same pass because they are small and touch the same file.

## Baseline

- **Before (T001, 2026-12-19):**
  - compile OK;
  - full non-sim run (every test package except `sim` / `simdemo`): 393 tests, 22 failures, 1 skipped. That is identical to spec 004's wider check, with the same 8 failing classes: DriveDirectionIntakeController, FlowerMechInterlock, HiveTagLocalizer, IntakeActions, MotorPowerRPSDataCollector, PathPlanningPickupDemo, RobotFootprint, TurretAutoAlign;
  - `SharedDataRawSensorsTest` is included and passes.
- **After (T011, 2026-12-19):**
  - compile OK;
  - `RawSensorsFromBoardTest` 7/7 pass (red first: compile failure on missing factories);
  - `SharedDataRawSensorsTest` 11/11 pass;
  - full non-sim run: 400 tests (393 + 7 new), 22 failures, 1 skipped, the same 8 classes as before; no sim test ran;
  - producer gate: `SharedData.setPodCounts` / `setOctoImu` are called at `OctoQuadOdo` lines 174–175.
- **T012 diff review:**
  - `OctoQuadOdo.updateAll` changes only the read/publish order, the removed `setRawIMU` line, the slimmer `Tick` and `publishHub()`. No pose-math line changed (SC-006).
  - `readMs` now covers the combined read and is measured before publish and before the hub read.
- **Deviations:**
  - The CSV columns in `OctoQuadSharedDataTest` use the file's existing snake_case: `board_raw_x_mm, board_raw_y_mm, board_raw_hdg_deg, raw_seq, pod_seq`.
  - The OpMode builds `OctoQuadOdo` itself rather than through `startOdometry`, so it also calls `SharedData.resetRawSensors()` first.
- `.specify/feature.json` repointed to `specs/006-calibrate-odometry-pods`.
- **After the advisor review:**
  - `OctoQuadSharedDataTest` was `@Disabled`, so it was unrunnable; the annotation is removed. Because of this, no pre-change robot baseline exists. SC-003 and quickstart now allow judging on the post-change number.
  - SC-004 allows ±2 reads.
