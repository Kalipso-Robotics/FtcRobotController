# Feature Specification: Octo Accuracy Benchmark

**Feature Branch**: `003-octo-accuracy-benchmark` (spec directory only; work stays on `master`)

**Created**: 2026-12-19

**Status**: Draft

**Input**: User description: "OctoQuad odometry accuracy test OpMode ("Octo Accuracy Benchmark"). Decide with evidence whether the robot's odometry can meet <50 mm x/y and <1 deg heading error after a 2:30 auto+TeleOp-length session (stretch <2 in), and WHICH estimator gets closest, without changing match odometry." (Full input: see the conversation of 2026-12-19, and the background in `docs/odometry-drift-investigation-2026-12-19.md`.)

## Background

Match odometry today takes its pose from the tracking board's built-in localizer. That localizer uses two pods (the right parallel pod and the perpendicular pod) plus the board's gyro. The third pod (left parallel) is never used in a match.

The 2026-12-19 investigation found:
- no drift while parked;
- no glitch jumps;
- no gyro clipping;
- verified counts/mm.

It also found that heading reads about −2.5° at every "TeleOp start → square corner" check. Every past calibration measured *constants*. None measured *end-to-end accuracy against physical truth under real driving*, and none compared estimators. This benchmark fills that gap. It is a measuring instrument: it changes nothing on the match path.

## User Scenarios & Testing *(mandatory)*

### User Story 1 - Separate the three explanations for the −2.5° heading error (Priority: P1)

The operator runs the benchmark once, with three short protocols:
- **checkpoint repeatability:** re-seat the robot in the same corner several times;
- **spin-scale:** several full turns each way, then a squared return;
- **start-pose:** place the robot as the auto does, then push it square into the corner.

The summary then states which explanation fits the data:
- IMU heading scale on real turns;
- start-pose placement;
- corner squareness.

**Why this priority**: Heading is the dominant error term: 1° is about 17 mm per metre driven. The next fix depends on which of the three explanations holds, and the existing logs can't tell them apart.

**Independent Test**: Run only these three protocols. The summary reports the heading error of each estimator at each checkpoint, plus the spread of the repeatability seats, which is enough to rule each explanation in or out.

**Acceptance Scenarios**:

1. **Given** the robot calibrated and seated in the near corner, **When** the operator re-seats it 5 times and records a checkpoint each time, **Then** the summary reports the spread of each estimator's heading across the seats (the checkpoint noise floor).
2. **Given** a zeroed corner checkpoint, **When** the operator drives N full turns CW at full speed, returns squared, and records, then does the same CCW and at half speed, **Then** the summary reports the heading error per run for the IMU-based and pod-based estimators. It also reports the implied heading scale per direction and speed.
3. **Given** a zeroed corner checkpoint, **When** the operator turns the robot N full turns **by hand** against a wall (the condition the current heading scalar was calibrated under) and records, **Then** the summary compares that heading error with the driven spins. A hand spin off by about 4% means the scalar is being applied wrongly. A clean hand spin with off driven spins means the error depends on turn rate.
4. **Given** the run initialized at the auto's declared start pose (not the corner) with the robot placed as the auto places it, **When** the operator pushes it square into the corner without driving and records, **Then** the summary reports the heading difference between the start placement and the corner.

---

### User Story 2 - Compare estimators over a match-length drive (Priority: P2)

The operator drives a free lap of about 2:30, like a match, and ends square in a corner. The summary gives each estimator's x, y and heading error at the end, and says whether any of them meets 50 mm and 1°.

**Why this priority**: This answers the headline question, which estimator and how close to target, under the same driving that produced the real drift.

**Independent Test**: Run only the free lap. One end-of-lap checkpoint gives a table of error per estimator.

**Acceptance Scenarios**:

1. **Given** a start checkpoint at a known corner, **When** the operator drives about 2:30 and records an end checkpoint at a known corner, **Then** the summary lists the x/y/heading error for every estimator and marks each one pass or fail against 50 mm and 1° (and against 2 in).
2. **Given** a lap with a collision or pod slip, **When** the pod heading and IMU heading suddenly diverge, **Then** the run log shows the time and size of that divergence.

---

### User Story 3 - Calibrate the pod-heading reference (Priority: P1, prerequisite for B and D)

Before any pod-based heading can judge the gyro, the operator does several straight pushes by hand along a wall, forward and back, where true heading change is exactly zero. The benchmark fits the relative scale of the two parallel pods from these pushes.

**Why this priority**: Pod heading is extremely sensitive to the two parallel pods' relative scale. A 0.5% mismatch over a 3 m straight is about 5.6° of phantom rotation. The current per-pod values have 0.9–1.7% per-push spread. Without this step, estimators B and D could wrongly blame or clear the gyro.

**Independent Test**: Run only the wall pushes. The summary reports the fitted relative scale and its residual. The residual pod heading on a straight push after the fit should be near zero.

**Acceptance Scenarios**:

1. **Given** the robot flush against a wall, **When** the operator pushes it straight several times (any lengths, no exact stops), **Then** the benchmark reports a least-squares relative pod scale. B and D use it for the rest of the session, and the value is saved for offline re-scoring.

---

### User Story 4 - Isolate distance scale (Priority: P3)

The operator drives one straight traverse from the near corner to the far corner and records both ends. The summary gives the distance-scale error along the field.

**Why this priority**: Scale is already believed small (−0.43% from one traverse). This repeats that measurement with clean protocol, so it is lower priority.

**Independent Test**: Run only the traverse and read the along-track error as a percentage of distance.

**Acceptance Scenarios**:

1. **Given** a near-corner checkpoint, **When** the operator drives straight to the far corner and records, **Then** the summary reports along-track error in mm and in % of distance for each estimator.

---

### Edge Cases

- **A board read fails its integrity check, or the localizer is not RUNNING:** the sample is discarded, counted, and never used by any estimator. The run continues, and the count appears in the summary.
- **The board is not RUNNING at init:** the benchmark refuses to start and says why.
- **The robot moves during gyro calibration:** calibration is treated as failed, and the run cannot start.
- **A checkpoint is recorded while the robot is moving:** it is rejected and flagged.
- **A checkpoint is recorded far from its declared truth pose** (for example the wrong corner was selected): it is still recorded, with a "suspect" flag, and kept out of pass/fail.
- **The operator miscounts spin turns:** the turn count comes from the data, rounded to whole turns. A heading off by more than half a turn from a whole number flags the run.
- **The match OpModes run after the benchmark:** they start from a clean localizer and inherit nothing from the benchmark. This includes the risky sequence "benchmark → TeleOp with no auto between". Today OctoStartup, OctoTune and CompareOdometryTest reset the board without clearing the match odometry's carried state, which gives TeleOp a false jump on its first tick.
- **Fast turns at a low tick rate** (about 300°/s at 10–15 ms ticks is 3–4.5° per step): estimators integrated on the robot controller must not be penalized by sample-rate error relative to the board's own integration.

## Requirements *(mandatory)*

### Functional Requirements

**Data capture**

- **FR-001**: Each tick, the benchmark MUST capture in one read the board's fused pose and status, its integrity result, and the raw counts of all three pods.
- **FR-002**: Samples that fail integrity or come from a non-RUNNING localizer MUST be discarded and counted, never fed to any estimator.
- **FR-003**: The per-tick log MUST record enough raw data (raw counts, board pose, timestamps, and the constants in effect) to recompute any estimator offline with different constants, without re-running the robot.

**Estimators**

All four MUST be computed live, side by side, from the same samples:

- **FR-004**: **A**, the board's fused pose, exactly as match odometry uses it.
- **FR-005**: **B**, three-pod odometry: heading from the two parallel pods, translation from all three pods.
- **FR-006**: **C**, translation from the average of the two parallel pods plus the perpendicular pod, with heading from the gyro.
- **FR-007**: **D**, the difference between gyro heading and pod heading, as a running slip / gyro-scale indicator.
- **FR-007a**: Estimators integrated on the robot controller (B, C) MUST use arc or midpoint integration, and every tick interval MUST be logged, so sample-rate error cannot pass for estimator quality.
- **FR-007b**: B and D MUST use the relative parallel-pod scale fitted in User Story 3 when one exists, and MUST report which scale they used.

**Ground truth**

- **FR-008**: Ground truth MUST come only from physical checkpoints. The operator seats the robot at a known pose (a field corner, or flush against a wall at a taped mark) and presses a button to record it. Vision MUST NOT be used as truth.
- **FR-009**: Every checkpoint MUST store, for each estimator, its declared truth pose, the time, its error in x, y and heading, and whether the robot was still.

**Protocols and operation**

- **FR-010**: The operator MUST be able to choose in init which protocol to run: wall-push pod-scale fit, repeatability, spin-scale (hand and driven), start-pose, free lap, or traverse. Each protocol MUST initialize at its own declared truth pose: the corner for most protocols, the auto's declared start pose for start-pose. On-screen prompts MUST lead them through each step.
- **FR-011**: The benchmark MUST NOT move the robot by itself. Movement is by hand or by the operator driving with the gamepad. No pass/fail gate may depend on the operator's precision; for example, the spin turn count is inferred and rounded.
- **FR-012**: The benchmark MUST start from a freshly calibrated localizer with the robot still. It MUST clear the match odometry's carried state both at start and at stop, so that no later match OpMode (with or without an auto in between) inherits a stale reference.

**Outputs**

- **FR-013**: The benchmark MUST write the per-tick log and a summary file to robot storage, under fixed names, so they can be pulled after the session.
- **FR-014**: Live telemetry MUST show the four estimators' headings, the discarded-sample count, and the errors at the last checkpoint.
- **FR-015**: At init the benchmark MUST record the board firmware version and localizer status. It MUST refuse to run unless the localizer reports RUNNING.
- **FR-015a**: The summary MUST regress D (gyro − pod heading) against cumulative absolute rotation and against cumulative distance, over the whole session. The rotation slope estimates gyro scale relative to the pods. The distance slope estimates residual relative pod scale. This lets a free lap test the scale explanation without relying on how precisely the spins were done.
- **FR-016**: The summary MUST end with a conclusion table:
  - pass/fail per estimator against the targets (50 mm and 1°; stretch 2 in);
  - which heading explanation (scale, start placement, squareness) the data supports, or "inconclusive" with the reason.

### Key Entities

- **Sample**: one tick's raw read. It holds the time, an integrity flag, localizer status, the board pose, and raw counts for the three pods.
- **Estimate**: one estimator's pose (x, y, heading) at a sample.
- **Checkpoint**: an operator-recorded moment. It holds the declared truth pose, a protocol step label, a still/moving flag, and per-estimator errors.
- **Run summary**: the session's firmware version, constants in effect, discarded-sample count, per-protocol results, and the conclusion table.

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001**: After one robot session of at most 30 minutes, the team can name the explanation for the heading error (scale, start placement or squareness) with supporting numbers, or state exactly which extra measurement is needed.
- **SC-002**: After one free lap, the team has an error table for all four estimators and knows whether any meets 50 mm and 1° (and 2 in).
- **SC-003**: The checkpoint noise floor (re-seat spread) is known, so any later claim of sub-degree accuracy can be judged against it.
- **SC-004**: Running the benchmark does not change the match-day odometry behavior. Both auto → TeleOp and benchmark → TeleOp (no auto) afterwards start and track exactly as they would on a freshly booted robot.
- **SC-005**: Any estimator variant can be re-scored from the saved logs without another robot session.

## Assumptions

- The SDK driver in use (FTC SDK 11.0.0) already supports the MK2's firmware-v3 localizer. No separate vendor driver is needed or wanted (see the guide review below).
- Truth poses are the existing measured corner poses (near corner and far corner, from the field config), plus any taped wall marks the operator declares. Those corner values were measured on 2026-11-22 to the wheelbase centre, while the board now tracks the footprint centre (about 7 mm away). The repeatability protocol measures, rather than assumes, how good a corner seat is.
- Current constants (counts/mm for all three pods, track width, heading scalar, TCP offsets) are taken as-is. Estimator B depends on track width, which is used here for the first time as a pose input.
- Driving protocols are a deliberate driver-run verification, which the team's rule permits (calibration stays hand-driven). Spin speed "full" and "half" are the driver's stick, not a commanded rate.
- **Extend or replace (the plan decides):** `CompareOdometryTest` already does the bulk read, compares the board with the legacy three-pod estimator, and shows the pod heading. Its 2026-12-11 log has the legacy estimate thousands of mm off while the robot was static. The plan must find out why before reusing any of it, then either extend that OpMode or replace it (retiring the old one). The goal is to reduce the number of Octo test OpModes, not add a seventh.
- The benchmark is a separate test OpMode. Match OpModes, the match odometry and the Limelight path are untouched; changing or fusing match odometry is out of scope and follows from this benchmark's results.

## Reference review: `root_OctoQuad-FTC-Agent-Guide.md`

Checked against this repo on 2026-12-19:

- **Outdated: driver advice.** The guide says MK2/firmware v3 needs the vendor's separate `OctoQuadFWv3` driver, and it assumes SDK 9.2.0. This repo is on SDK **11.0.0**, whose built-in `OctoQuad` driver targets firmware major version 3 (`OctoQuadImpl.SUPPORTED_FW_VERSION_MAJ = 3`). Copying the vendor driver in would create the type mix the guide itself warns against.
- **Wrong name:** `isPoseDataValid()` is called `isDataValid()` in SDK 11 (CRC plus RUNNING, same meaning).
- **Already followed by current code:**
  - parameters applied before the localizer reset;
  - waiting for RUNNING, with a timeout and a stop check;
  - directions set on the board, never negated downstream;
  - no `resetEverything()` at init and no flash writes;
  - one bulk read;
  - CRC failures discarded and counted.
- **Not covered by the guide, and covered by this spec:**
  - end-to-end accuracy against physical truth;
  - checkpoint repeatability;
  - heading scale under driven turns;
  - use of the third pod;
  - offline re-scoring.

  The guide is a commissioning checklist. It does not test whether accuracy can improve.
