# Implementation Plan: Raw Sensor Producer

**Branch**: `005-raw-sensor-producer` (spec directory only; work stays on `master`) | **Date**: 2026-12-19 | **Spec**: [spec.md](spec.md)

**Input**: Feature specification from `specs/005-raw-sensor-producer/spec.md`

## Summary

`OctoQuadOdo` becomes the one writer of the spec 004 raw slots:
- It swaps `readLocalizerData` for the SDK's combined `readLocalizerDataAndAllEncoderData`.
- Each tick after Start, it publishes `PodCounts`, `OctoImu` and `OctoLocalizer` with one shared `seq`, valid or not.
- When `OdometryConfig.PUBLISH_HUB_IMU` is on, it also publishes `HubImu`.

Board blocks become samples through three small static factories on the spec 004 sample classes, which are tested on the desk. `startOdometry` resets the raw slots first. The board fields on `Tick` and the `setRawIMU` call in `OctoQuadOdo` go away. The pose math is untouched.

## Technical Context

**Language/Version**: Java 8 (Android, FTC SDK 11.0.0)

**Primary Dependencies**: FTC SDK `OctoQuad` (MK2), `IMU`; the existing `SharedData`, `RawSensors`, `OctoConfig`, `OdometryConfig` and `IMUModule`

**Storage**: N/A (in-memory volatile slots; existing CSV in the test OpMode)

**Testing**: JUnit 4.12 desk tests: `./gradlew :TeamCode:testDebugUnitTest --tests '*.kalipsorobotics.localization.RawSensorsFromBoardTest'`, plus the full non-sim run

**Target Platform**: REV Control Hub, odometry executor thread

**Project Type**: FTC robot code (single Android module, `TeamCode`)

**Performance Goals**: median board read time rises by 2 ms or less (SC-003)

**Constraints**:
- No Gradle edits.
- Don't edit OctoConfig.
- No flash writes.
- Never run the sim.
- Don't start OpModes; Darren runs the robot.
- Don't commit.

**Scale/Scope**: 4 main files changed, 1 test OpMode changed, 1 new test file

## Constitution Check

`.specify/memory/constitution.md` is still the unfilled template, so the gates come from the team's standing rules:

| Gate | Status |
|---|---|
| Protected files (OctoConfig, dated measurements) untouched | PASS: OctoConfig is only read (`CH_*`) |
| No Gradle change | PASS |
| Reuse existing helpers; no new abstraction with one user | PASS: factories live on the existing sample classes; no new mapper class or interface |
| Logic leaves a runnable check | PASS: desk test for the mapping (FR-007) |
| Robot verification by Darren, not the sim | PASS: quickstart robot steps |
| Match behavior unchanged except the read call | PASS: pose math lines untouched (SC-006) |

Re-checked after design: still PASS.

## Project Structure

### Documentation (this feature)

```text
specs/005-raw-sensor-producer/
├── spec.md
├── plan.md
├── research.md
├── quickstart.md
├── checklists/requirements.md
└── tasks.md
```

No data-model.md (the entities are spec 004's, unchanged) and no contracts/ (no new external interface).

### Source Code (repository root)

```text
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics/
├── localization/RawSensors.java        # + PodCounts.from, OctoImu.from, OctoLocalizer.from, HubImu.of
├── localization/OctoQuadOdo.java       # combined read, publish, hub read, Tick slimmed, setRawIMU call gone
├── localization/OdometryConfig.java    # + PUBLISH_HUB_IMU = false
├── utilities/OpModeUtilities.java      # resetRawSensors() first; hand IMUModule to OctoQuadOdo
└── test/octoquad/OctoQuadSharedDataTest.java  # board columns from raw slots, labelled raw

TeamCode/src/test/java/org/firstinspires/ftc/teamcode/kalipsorobotics/
└── localization/RawSensorsFromBoardTest.java   # new
```

**Structure Decision**: The factories go on the sample classes so that the "raw means raw" rule and the code that enforces it sit in one file (research R1). `OctoQuadOdo` only orchestrates.

## Complexity Tracking

None.
