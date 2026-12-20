---

description: "Task list for Shared Raw Sensors"
---

# Tasks: Shared Raw Sensors

**Input**: Design documents from `specs/004-shared-raw-sensors/`

**Prerequisites**: [plan.md](plan.md), [spec.md](spec.md), [research.md](research.md), [data-model.md](data-model.md), [contracts/shared-data-raw-api.md](contracts/shared-data-raw-api.md), [quickstart.md](quickstart.md)

**Tests**: Requested by the spec ("unit tests prove immutability, EMPTY defaults, reset, and seq matching"). Tests are written first and must fail (here, a compile failure counts as red) before the code they cover exists.

**Organization**: Tasks are grouped by user story. US1, US2 and US4 are P1; US3 is P2.

## Format: `[ID] [P?] [Story] Description`

- **[P]**: can run in parallel (different files, no unfinished dependency)
- **[Story]**: US1–US4 from spec.md

## Path Conventions

- `main/` = `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics/`
- `test/` = `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/kalipsorobotics/`
- **Rules:**
  - Java 8 (no records).
  - No Gradle edits.
  - Never run the `sim` test package.
  - Don't touch `localization/OctoConfig.java`.
  - Don't commit.

---

## Phase 1: Setup

**Purpose**: Record a baseline so SC-004 ("existing tests unchanged") can be proven.

- [X] T001 Run `./gradlew :TeamCode:compileDebugJavaWithJavac -q` and `./gradlew :TeamCode:testDebugUnitTest --tests '*.localization.*' --tests '*.utilities.*' --tests '*.test.octoquad.*'` from the repo root. Record pass/fail counts in `specs/004-shared-raw-sensors/tasks.md` under "Baseline" (bottom of this file). If anything already fails, stop and report it: it isn't this feature's to fix.

---

## Phase 2: Foundational (blocks all stories)

**Purpose**: The four immutable sample types. Every test and slot depends on them.

- [X] T002 Create `main/localization/RawSensors.java`:
  - a `public final class RawSensors` with a private constructor;
  - four `public static final` nested classes: `PodCounts`, `OctoImu`, `OctoLocalizer`, `HubImu`.

  Each class has:
  - only `public final` fields: the common `seq`, `tNanos` and `valid` (data-model.md "Common fields"), plus its own fields;
  - one all-args constructor;
  - a `public static final EMPTY`, per research R4: seq 0, tNanos 0, valid false, facts 0, `OctoLocalizer.status = OctoQuad.LocalizerStatus.NOT_INITIALIZED`;
  - a short `toString()` for logging.

  Fields, all per data-model.md:
  - `PodCounts.x`, `PodCounts.y`, `PodCounts.x2`;
  - `OctoImu.headingRad`, `OctoImu.turnRateRadS`;
  - `OctoLocalizer.status`, `OctoLocalizer.xMm`, `OctoLocalizer.yMm`, `OctoLocalizer.vxMmS`, `OctoLocalizer.vyMmS`;
  - `HubImu.yawRad`, `HubImu.yawRateRadS`.

  Javadoc on each class states its validity rule and what the board or hub has already applied: data-model.md, and spec FR-005/FR-010. The class Javadoc states:
  - "raw means raw, no conversion here";
  - the single-writer rule (FR-009);
  - the same-read `seq` rule (FR-006 / contract consumer rules 1–2, 5).

  No other code.

**Checkpoint**: `./gradlew :TeamCode:compileDebugJavaWithJavac -q` passes.

---

## Phase 3: User Story 1 — A consumer reads raw facts without touching hardware (P1) 🎯 MVP

**Goal**: Four never-null, immutable slots in SharedData.

**Independent Test**: `SharedDataRawSensorsTest`. The EMPTY defaults, held-sample and finality tests pass.

### Tests (write first, must fail)

- [X] T003 [US1] Create `test/utilities/SharedDataRawSensorsTest.java`, JUnit 4, in the style of `test/utilities/SharedDataHiveDownTest.java`, with `@Before` and `@After` that call `SharedData.resetRawSensors()`. Add:
  - `emptyBeforeFirstPublish`: each of the four getters returns its class's `EMPTY` (same instance), with `valid == false` and `seq == 0`;
  - `heldSampleUnchangedAfterNewerPublish`: publish PodCounts seq 1, hold it, publish seq 2, and assert the held object still has seq 1 and its original counts. Repeat for the other three slots;
  - `allSampleClassesAndFieldsFinal`: reflection over the four nested classes asserts `Modifier.isFinal` on each class and on every declared non-static field (research R8);
  - `setterRejectsNull`: each setter throws `NullPointerException` on null.

  Run it. It must fail to compile, because the SharedData accessors don't exist yet.

### Implementation

- [X] T004 [US1] In `main/utilities/SharedData.java`, **additions only**:
  - a section comment `// ---- Raw sensor layer (spec 004): facts as hardware reports them; see RawSensors ----`;
  - four `private static volatile` fields (`podCounts`, `octoImu`, `octoLocalizer`, `hubImu`), each initialized to its class's `EMPTY`;
  - getters and setters exactly as in `contracts/shared-data-raw-api.md`. Getters return the reference without copying. Setters use `Objects.requireNonNull`.

  Javadoc on the getters: "never null, immutable, hold freely". Javadoc on the setters: "odometry thread only". Also add `resetRawSensors()`, which sets all four to `EMPTY`. T003's `@Before` needs it. US3 only adds its test, Javadoc and the call site.
- [X] T005 [US1] Run `./gradlew :TeamCode:testDebugUnitTest --tests '*SharedDataRawSensorsTest'`. All T003 tests pass.

**Checkpoint**: US1 complete. Consumers can read four clean slots.

---

## Phase 4: User Story 2 — Match facts from the same instant (P1)

**Goal**: The `seq` contract is proven and documented.

**Independent Test**: The seq tests in `SharedDataRawSensorsTest` pass.

- [X] T006 [US2] Add to `test/utilities/SharedDataRawSensorsTest.java`:
  - `boardSlotsShareSeqPerRead`: publish one "read" (PodCounts, OctoImu and OctoLocalizer, all seq 7, same tNanos) and assert all three seq are equal. Publish the next read at seq 8 and assert all three advanced;
  - `detectsReadInProgress`: publish PodCounts seq 9 only, and assert `getPodCounts().seq != getOctoImu().seq`. This is the consumer "read again" signal from contract rule 1;
  - `hubImuSeqIndependent`: publish HubImu seq 1 between board reads and assert board seq values are unaffected.

  These test the contract, so they may pass right away once T004 exists. That's acceptable: the behavior comes from the design, not new code.
- [X] T007 [US2] Check that the `RawSensors` class Javadoc (T002) and the `SharedData` raw-section comment (T004) state contract rules 1, 2 and 5 from `contracts/shared-data-raw-api.md`. Add a sentence if one is missing. Files: `main/localization/RawSensors.java`, `main/utilities/SharedData.java`.

**Checkpoint**: US2 complete.

---

## Phase 5: User Story 4 — Existing pose consumers unaffected (P1)

**Goal**: Prove the change is inert for the match path.

**Independent Test**: The baseline test run is unchanged, and the SharedData diff is additions only.

- [X] T008 [US4] Run `git diff --unified=0 TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics/utilities/SharedData.java` and confirm there are no removed or changed lines, only `+` lines. Run `git diff --stat` and confirm the only touched files are the ones listed in plan.md "Source Code".
- [X] T009 [US4] Re-run the T001 test command and compare it with the Baseline section. The counts must be the same plus the new tests, with no test files edited (`git diff --stat TeamCode/src/test` shows only the new test file).

**Checkpoint**: US4 complete.

---

## Phase 6: User Story 3 — OpMode start leaves no stale raw facts (P2)

**Goal**: One raw-layer reset in SharedData, proven by a test. Calling it from `startOdometry` belongs to the producer follow-up (spec FR-013, research R6), so this feature touches no match-path file.

**Independent Test**: The reset test passes.

- [X] T010 [US3] Add `resetClearsAllFour` to `test/utilities/SharedDataRawSensorsTest.java`: publish non-empty samples to all four slots, call `SharedData.resetRawSensors()`, and assert each getter returns its `EMPTY`.
- [X] T011 [US3] Give `resetRawSensors()` (added in T004) in `main/utilities/SharedData.java` its Javadoc: "safe any time; belongs first in startOdometry, every time, before the odometry thread starts. The call is wired by the producer feature (spec 004 FR-013). Raw facts are per-read, so nothing is lost."
- [X] T012 [US3] Run `./gradlew :TeamCode:testDebugUnitTest --tests '*SharedDataRawSensorsTest'` and the compile command. Both pass.

**Checkpoint**: All stories complete.

---

## Phase 7: Polish & Cross-Cutting

- [X] T013 Run every command in `specs/004-shared-raw-sensors/quickstart.md`, steps 1–4. Record results under "Baseline" as "After".
- [X] T014 Hand off: report the diff summary to Darren. Leave it uncommitted. Name the producer follow-up (plan.md "Follow-ups" item 1: combined read, reset call site, retiring the second homes) as the next spec.

---

## Dependencies & Execution Order

- **T001 → T002 → T003 → T004 → T005** in order. Phase 2 blocks everything, because the tests need the types to compile.
- **After T005, three independent branches:**
  - US2: T006 → T007;
  - US4: T008 → T009;
  - US3: T010 → T011 → T012.

  US2 and US3 both edit the same test file, so run those two one after the other, not at the same time.
- **T013 needs all stories done. T014 comes last.**

## Parallel Opportunities

Few: nearly every task touches `SharedData.java` or the one test file. T008 (a read-only diff check) can run while T010 is being written.

## Implementation Strategy

1. **MVP = Phases 1–3 (US1).** That gives four clean, never-null slots, enough for a producer feature to start.
2. Add US2 (the seq contract), then US4 (prove inert), then US3 (reset test and Javadoc).
3. Stop at T014. Producer wiring is a separate spec and isn't started here.

## Baseline

- **Before (T001, 2026-12-19):**
  - compile OK;
  - `*.localization.*`, `*.utilities.*`, `*.test.octoquad.*`: 8 classes, 53 tests, 0 failures, 0 errors.
- **After (T013, 2026-12-19):**
  - compile OK;
  - same filter: 9 classes, 64 tests (53 + 11 new in `SharedDataRawSensorsTest`), 0 failures, 0 errors;
  - `SharedDataRawSensorsTest` alone: 11/11 pass;
  - T003 red confirmed (compile failure, missing SharedData accessors) before T004;
  - `SharedData.java` diff: 65 added lines, 0 removed;
  - no existing test file changed.
  - Other modified files in the tree (`AprilTagConfig.java`, `docs/robot/expected-behavior.md`) predate this feature.
- **Wider check (every non-sim package; `sim` and `simdemo` excluded):**
  - 393 tests, 22 failures, 1 skipped. Failing classes: DriveDirectionIntakeController, IntakeActions, TurretAutoAlign, FlowerMechInterlock, PathPlanningPickupDemo, RobotFootprint, MotorPowerRPSDataCollector, HiveTagLocalizer.
  - These 22 already fail without spec 004: with HEAD `SharedData.java` restored and the two new files removed, the same 65 tests give the same 22 failures.
  - They aren't this feature's to fix.
