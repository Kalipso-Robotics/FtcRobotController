# Implementation Plan: Calibrate Odometry Pods

**Branch**: none (master, uncommitted) | **Date**: 2026-12-19 | **Spec**: [spec.md](spec.md)

**Input**: Feature specification from `specs/006-calibrate-odometry-pods/spec.md`

## Summary

One hand-driven calibration OpMode, "Calibrate Odometry Pods". It re-measures `COUNTS_PER_MM_X/X2/Y`, `IMU_HEADING_SCALAR` and `TRACK_WIDTH_MM` from spec 004's shared raw sensor slots, and replaces the four existing calibration OpModes. The procedures follow the official OctoQuad Quickstart and samples:
- long taped pushes for counts per mm;
- N turns against an edge, after RUNNING plus a 10 s settle, for the scalar;
- the same spins for track width;
- samples that fail CRC are discarded.

The scalar uses the relative form `S0 × 2πN / reported`, which is mathematically equal to the official form (research R2) and avoids a second board writer.

All precision rules and all button rules live in small pure classes tested with JUnit. The OpMode only wires SharedData, the gamepad, telemetry, and the log file.

## Technical Context

- **Language/Version:** Java 8 (FTC SDK 11.0.0, Android). No records or streams-heavy code.
- **Primary Dependencies:** FTC SDK (`Gamepad.xWasPressed()` edge detection, `OctoQuad.LocalizerStatus`). Spec 004's `RawSensors` and `SharedData` raw getters. `MathFunctions.angleWrapRad`. `KFileWriter`.
- **Storage:** one CSV log per session in RobotLogs.
- **Testing:** JUnit 4.12 desk tests in `TeamCode/src/test/.../kalipsorobotics/calibration/`. Robot validation is Darren's run (quickstart "Robot").
- **Target Platform:** REV Control Hub with the OctoQuad MK2.
- **Project Type:** FTC robot code, a test/calibration OpMode.
- **Performance Goals:** the loop polls SharedData each OpMode loop (about 50 Hz or faster). Hand spins of about 1 turn/s stay far below the π/2-per-sample gap limit.
- **Constraints:**
  - Hand motion only.
  - No writes to OctoConfig or the board.
  - Never edit Gradle.
  - No laptop sim.
  - Don't commit.
  - OctoConfig is protected.
- **Scale/Scope:** 5 pure classes, 1 OpMode, and about 5 test classes. The retirement task deletes 4 old OpModes after the robot run.

## Constitution Check

*GATE: Must pass before Phase 0 research. Re-check after Phase 1 design.*

`.specify/memory/constitution.md` is an unfilled template, so the gates come from the team's standing rules:

| Gate | Status |
|---|---|
| Calibration OpModes are hand-driven, and no gate relies on precise movement | PASS. Every gate is a sign test, magnitude threshold, or statistic over trials. The turn count is rounded, not hit exactly. |
| Measured constants are protected and pasted by a human | PASS. Display and log only (FR-002). |
| Single writer per raw slot (spec 004) | PASS. Read only. The scalar uses the relative formula, with no board reconfiguration. |
| No laptop sim; desk tests are JUnit only | PASS. |
| Reuse existing helpers before writing new ones | PASS. SDK edge detection, `angleWrapRad`, `KFileWriter`. A stats helper doesn't exist yet, so it's added. |
| Never edit Gradle; never commit | PASS. |
| Darren runs the robot | PASS. Robot steps are his. Retirement (US6) waits for his report. |

**Post-design re-check:** still PASS. Phase 1 added no hardware access beyond the SharedData getters.

## Project Structure

### Documentation (this feature)

In `specs/006-calibrate-odometry-pods/`:
- `spec.md`
- `plan.md`
- `research.md`
- `data-model.md`
- `contracts/operator-controls.md`
- `quickstart.md`
- `checklists/requirements.md`
- `tasks.md` (from /speckit-tasks)

### Source Code

Paths are under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics/`.

**New:**
- `calibration/CalibrationMath.java`: limits, stats, push and spin evaluation, verdicts.
- `calibration/HeadingTracker.java`: unwrapping, max step, max deviation.
- `calibration/SignCheck.java`: gesture latches.
- `calibration/CalibrationFlow.java`: state machine and session.
- `calibration/CalibrationScreen.java`: telemetry text, including the gamepad drawing.
- `calibration/CalibrateOdometryPods.java`: the `@TeleOp(group = "Calibration")` OpMode.

**Deleted in the final task, only after Darren's robot run:** `test/octoquad/OctoTune.java`, `OctoGroundTruthCpm.java`, `OctoGroundTruthSpin.java` and `OctoStartup.java`. Before deleting, grep for references to anything in them. `OctoGroundTruthSpin` uses `OctoGroundTruthCpm.SPEC_CPM`.

**New tests** in `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/kalipsorobotics/calibration/`:
- `CalibrationMathTest`
- `HeadingTrackerTest`
- `SignCheckTest`
- `CalibrationFlowTest`
- `CalibrationScreenTest`

**Structure Decision:** a new `calibration` package keeps the tool and its pure logic together and out of the match path. Nothing in `localization/`, `utilities/` or any OpMode used in matches changes.

## Dependencies

- **Hard dependency on spec 005 (producer):** the raw slots must actually be published on the robot. Task T001 checks this and stops if not. Desk tests don't need it, because they feed samples directly.
- **Spec 004:** `RawSensors` and the `SharedData` raw getters, already implemented.

## Complexity Tracking

None. The design is 5 single-purpose classes and a thin OpMode. Automatic outlier rejection, the hub IMU cross-check and TCP measurement were considered and left out (research R6, spec Assumptions).
