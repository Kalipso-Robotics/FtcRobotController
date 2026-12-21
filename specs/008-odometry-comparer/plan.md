# Implementation Plan: Odometry Comparer

**Branch**: `master` (no branch; Darren owns git) | **Date**: 2026-12-20 | **Spec**: [spec.md](spec.md)
**Input**: Feature specification from `specs/008-odometry-comparer/spec.md`

## Summary

`OdometryComparer` is one new class, owned by `OctoQuadOdo` only when an OpMode opts in. On every odometry tick it:
- reads the same board sample plus the same tick's hub gyro;
- builds three CW-positive headings (octo, hub, pod);
- runs one dead-reckoning step (`Track`, ported from `CompareOdometryTest.LegacyOdometry` without the fallback) three times, once per heading source;
- writes a CSV row and a thinned logcat line.

`CompareOdometryTest` is rebuilt on top of it.

```
startOdometry(..., start, compare)
   compare=false ─► setComparer(null), setHubImu(null)   → tick unchanged, no hub read
   compare=true  ─► setComparer(new OdometryComparer(ou, start)), setHubImu(imu)

OctoQuadOdo.updateAll (odometry thread)
   readBoard ─► publishBoard ─► [prev ≠ lastWritten? → comparer.matchPoseChanged(prev)]
   ─► board pose math (unchanged) ─► publishHub (only if hubImu≠null)
   ─► comparer.update(pods, octoImu, hubImu, boardRobotX/Y, matchPose, intervalMs, readMs)
           headings: octo=sign·h   hub=−yaw/1.032 (Δ-accum)   pod=(L−R)/T
           Track×3:  WHEEL(pod)  WHEEL_HUB(hub)  WHEEL_OCTO(octo)
           ─► Snapshot (volatile)  ─► CSV row (KFileWriter, flush/50)  ─► Log.i("OdoCompare") ≤10 Hz
   executor finally ─► comparer.close()

CompareOdometryTest (OpMode thread): B → comparer.reset(start)+match reset; A → mark TRIAL; X → mark CHECK
```

## Technical Context

**Language/Version**: Java 8 language level (FTC SDK 11.0.0, Android Control Hub)
**Primary Dependencies**: FTC SDK `OctoQuad`, `IMU`; existing `KFileWriter`, `MathFunctions`, `OctoConfig`, `RawSensors`, `SharedData`
**Storage**: one CSV per opted-in run in `RobotLogs/`
**Testing**: JUnit 4 in `TeamCode/src/test/java` (`testDebugUnitTest`); robot run per `quickstart.md`
**Target Platform**: REV Control Hub, OctoQuad MK2 firmware v3, odometry thread at ~10–15 ms/tick
**Project Type**: FTC robot code (single Gradle module `TeamCode`)
**Performance Goals**: opted-out tick unchanged (SC-003). Opted-in, the comparer's math and row building take well under 1 ms; the hub read is measured (FR-012).
**Constraints**: no Gradle edits; no commits; `OctoConfig` constants read only; no statics that carry the opt-in across OpModes; no per-tick `String.format`
**Scale/Scope**: 3 headings, 5 poses, about 30 CSV columns; files of roughly 100 B × 80 Hz

## Constitution Check

*GATE: Must pass before Phase 0 research. Re-check after Phase 1 design.*

`.specify/memory/constitution.md` is an unfilled template, so the gates are the team's standing rules (same as specs 006 and 007):

| Gate | Status |
|---|---|
| Never edit Gradle; never commit, push or branch | PASS. Java only, uncommitted on master. |
| Reuse helpers (`MathFunctions.angleWrapRad`, `KFileWriter`, `OctoConfig` geometry) | PASS. The only new math is the ported `Track`, and it replaces the one in `CompareOdometryTest`, so there is still exactly one copy. |
| Measured constants are protected and not Dashboard-tuned | PASS. `OctoConfig` is read only. `HUB_IMU_HEADING_SCALAR` moves as a `static final`. |
| No laptop sim; desk tests are JUnit only | PASS |
| Darren runs the robot | PASS. Steps are in `quickstart.md`. |
| Match behavior unchanged | PASS. With the comparer null, the only tick change is a null check. `PUBLISH_HUB_IMU` was default off, so match OpModes never read the hub before either. |
| Calibration OpModes hand-driven | PASS. `CompareOdometryTest` is a test OpMode with a driver-run lap (unchanged), not a calibration tool. |

**Post-design re-check**: still PASS. Deleting `OdometryConfig.PUBLISH_HUB_IMU` removes a static Dashboard flag. Nothing reads `SharedData.getHubImu()` in main code (checked).

## Project Structure

### Documentation (this feature)

```text
specs/008-odometry-comparer/
├── spec.md
├── plan.md            # this file
├── research.md        # R1–R8
├── data-model.md
├── quickstart.md
├── contracts/
│   └── output-format.md   # CSV columns, event rows, logcat line, public API
└── checklists/requirements.md
```

### Source Code (repository root)

```text
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics/
├── localization/
│   ├── OdometryComparer.java        # NEW: headings, Track ×3, Snapshot, CSV + logcat
│   ├── OctoQuadOdo.java             # setComparer, match-reset detect, update call, hub gated on hubImu≠null
│   └── OdometryConfig.java          # delete PUBLISH_HUB_IMU
├── utilities/OpModeUtilities.java   # startOdometry(..., compare) overload; close comparer in octo executor finally
├── calibration/CalibrateOdometryPods.java  # comment only (PUBLISH_HUB_IMU reference)
└── test/octoquad/CompareOdometryTest.java  # rebuilt on startOdometry(compare=true) + comparer

TeamCode/src/test/java/org/firstinspires/ftc/teamcode/kalipsorobotics/localization/
└── OdometryComparerTest.java        # NEW: Track + headings + seeding + legacy agreement
```

**Structure Decision**: one production class plus one test class. `Track`, `Snapshot` and the heading math are nested in `OdometryComparer`, per Darren's naming decision ("just OdometryComparer"). The pure math is kept static or package-private so JUnit can test it without hardware.

## Complexity Tracking

No gate violations.
