# Implementation Plan: Shared Raw Sensors

**Branch**: `004-shared-raw-sensors` (spec dir only; work on `master`, uncommitted) | **Date**: 2026-12-19 | **Spec**: [spec.md](spec.md)

**Input**: Feature specification from `specs/004-shared-raw-sensors/spec.md`

## Summary

This feature adds a raw sensor layer to SharedData: four immutable sample types (`PodCounts`, `OctoImu`, `OctoLocalizer`, `HubImu`) in one new file. Each type is published through a `volatile` reference with a whole-object swap, never null (an `EMPTY` constant fills each slot until first use), and cleared by one `resetRawSensors()`. Calling the reset from `startOdometry` belongs to the producer follow-up.

No producer is wired in this feature, so match behavior is unchanged. The design follows the existing `OctoQuadOdo.Tick` pattern (see [research.md](research.md) R1).

## Technical Context

- **Language/Version:** Java 8 (`build.common.gradle`: source/target 1.8), so no records.
- **Primary Dependencies:** FTC SDK 11.0.0. The only SDK type used is `OctoQuad.LocalizerStatus`.
- **Storage:** N/A (in-memory static slots).
- **Testing:** JUnit 4.12, under `TeamCode/src/test/java/.../kalipsorobotics/utilities/`.
- **Target Platform:** REV Control Hub (Android). The unit tests run on the desktop JVM.
- **Project Type:** FTC robot code (single Android module, `TeamCode`).
- **Performance Goals:**
  - Reads allocate nothing.
  - A write allocates one small object, made by the future producer.
- **Constraints:**
  - No Gradle edits.
  - No laptop sim.
  - OctoConfig is not edited.
  - No change to the estimate layer or to existing accessors.
  - Work stays uncommitted on master.
- **Scale/Scope:**
  - 1 new source file, about 110 lines.
  - 1 new test file.
  - About 30 added lines in SharedData.
  - No match-path file touched.

## Constitution Check

The constitution is the unfilled template, so the gates are the team rules from CLAUDE.md and memory.

| Gate | Status |
|---|---|
| No Gradle edits | ✅ none |
| Protected files (OctoConfig, dated measurements) untouched | ✅ OctoConfig is referenced in docs only |
| No laptop sim run or cited | ✅ quickstart excludes the `sim` package |
| No OpMode started / robot motion | ✅ desk-only validation |
| Reuse existing helpers / patterns | ✅ `Tick` pattern; `toRobotFrame` stays the consumer's conversion |
| Git owned by Darren | ✅ no commits or branches |
| Measured constants not Dashboard-tuned | ✅ no constants added |

Post-design re-check: still all ✅. Complexity Tracking is not needed.

## Project Structure

### Documentation (this feature)

```text
specs/004-shared-raw-sensors/
├── spec.md
├── plan.md                         # this file
├── research.md                     # R1–R8 decisions
├── data-model.md                   # the four sample types
├── contracts/shared-data-raw-api.md
├── quickstart.md                   # desk validation
├── checklists/requirements.md
└── tasks.md                        # /speckit-tasks
```

### Source Code

```text
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics/
├── localization/RawSensors.java        # NEW: PodCounts, OctoImu, OctoLocalizer, HubImu (+ EMPTY)
└── utilities/SharedData.java           # ADD: 4 volatile slots, 4 get/set pairs, resetRawSensors()

TeamCode/src/test/java/org/firstinspires/ftc/teamcode/kalipsorobotics/
└── utilities/SharedDataRawSensorsTest.java   # NEW
```

**Structure Decision:** The sample types go in `localization/` because they're sensor facts about localization. The slots live in SharedData because that's the team's one shared-state hub. Putting all four types in one file keeps the whole raw contract readable in one place (research R2).

## Follow-ups (not in this feature)

1. **Producer:**
   - `OctoQuadOdo` switches to `readLocalizerDataAndAllEncoderData` and publishes the three board slots with a shared `seq`.
   - A hub IMU read publishes `HubImu`.
   - That feature decides the read-cost policy (measure first is recommended).
   - It calls `SharedData.resetRawSensors()` as the first line of `OpModeUtilities.startOdometry`, unconditionally and before the executor starts (research R6).
   - **It retires the "second homes"** of board facts that exist today, so "one fact, one home" really holds. Each one either goes away or is derived from the raw slots:
     - `PositionHistory.setRawIMU(prevBoardThetaRad)` (`OctoQuadOdo:220`);
     - `boardX`/`boardY`/`boardThetaRad` on `OctoQuadOdo.Tick`;
     - `SharedData.unhealthyCounter`, which becomes derivable by counting `valid == false` samples.
2. **Consumers:**
   - Spec 003's benchmark estimators read these slots.
   - `CompareOdometryTest` and the other Octo test OpModes stop reading the board themselves.
3. **Possibly later:** `FieldOrientedDrive` reads `HubImu` instead of the IMU directly.
