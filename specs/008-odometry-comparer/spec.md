# Feature Specification: Odometry Comparer

**Feature Branch**: `008-odometry-comparer` (spec directory only; work stays on `master`)

**Created**: 2026-12-20

**Status**: Draft

**Input**: User description: "Run several odometry estimators side by side on the robot, from the same raw sample each tick, to measure each method's drift across runs." Design agreed with Darren on 2026-12-20 (brainstorming): compute on the robot (no offline analysis), write to a CSV file and logcat, opt in per OpMode so matches pay nothing.

## Background

Specs 004 and 005 put the raw sensor facts into SharedData on every odometry tick:
- the three pod counts;
- the OctoQuad gyro;
- the OctoQuad's own position output;
- optionally, the Control Hub gyro.

Match odometry still uses only one method: the board's localizer. It uses the right parallel pod, the perpendicular pod and the board gyro. Nobody can yet say how much better or worse the other options drift on this robot:
- the Control Hub gyro;
- heading from the two parallel pods;
- last year's three-pod arc math.

Spec 003 designed estimators for this, but was never built. `CompareOdometryTest` already compares the board with a private copy of last year's math (`LegacyOdometry`, fed this robot's `OctoConfig` geometry). That copy is locked inside one OpMode, and it mixes in last year's IMU-fallback logic.

This feature computes every variant from the same sample on the same tick, on the robot, and logs them together. Any run of any OpMode that opts in then shows how each method drifts.

### The estimators

Headings (all in the robot's heading convention, the one the match pose uses):

| Name | Source |
|---|---|
| `octo` | OctoQuad gyro, as the board reports it (heading scalar already applied on the board), converted from the board frame |
| `hub` | Control Hub gyro yaw |
| `pod` | Difference of the two parallel pods, each with its own counts/mm, divided by track width |

Poses:

| Name | Translation | Heading |
|---|---|---|
| `BOARD` | Board localizer (right X pod + Y pod), raw, never rezeroed | board gyro |
| `MATCH` | The live match pose (BOARD plus any rezero/reset) | board gyro |
| `WHEEL` | Last year's three-pod arc math, both X pods | `pod` |
| `WHEEL_HUB` | Same | `hub` |
| `WHEEL_OCTO` | Same | `octo` |

The three WHEEL variants are one dead-reckoning step run three times with a different heading-change source.

## User Scenarios & Testing *(mandatory)*

### User Story 1 - Score a test lap for every method at once (Priority: P1)

The operator runs the comparison test OpMode, zeroes on a taped floor mark, drives a lap, returns to the mark and presses a button. The screen and the log show every pose's and every heading's error at the mark, from the one lap.

**Why this priority**: This answers the actual question: which method drifts least on this robot, by how much. One lap gives all the numbers, so no method is judged on a different run than another.

**Independent Test**: Run the reworked test OpMode for one lap. The TRIAL row has an x/y/heading error for BOARD, WHEEL, WHEEL_HUB and WHEEL_OCTO, and a heading error for octo, hub and pod.

**Acceptance Scenarios**:

1. **Given** the robot still on the tape mark, **When** the operator zeroes, **Then** every estimator reads the mark pose and the CSV gets a reset event row.
2. **Given** a lap driven and the robot back on the mark, **When** the operator records, **Then** one TRIAL row holds each estimator's error from the mark pose.
3. **Given** a second taped mark at a known offset, **When** the operator records there, **Then** one CHECK row holds each estimator's error from that offset, which shows scale error a return-to-start can't.
4. **Given** the robot is moving, **When** the operator presses zero or record, **Then** the press is refused and the screen says why (existing still-robot gates).

---

### User Story 2 - Every opted-in run logs drift over time (Priority: P1)

A developer adds the comparison to any OpMode that starts odometry (a test auto, a practice TeleOp copy) by passing one option. Every tick of that run goes to a CSV file, and a thinned stream goes to logcat. Both hold the raw inputs and every estimator's output, so how the methods drift apart over the whole run can be read afterwards.

**Why this priority**: Real driving (collisions, fast turns, defense) is where drift shows up, and a test lap may not reproduce it. Comparing the methods against each other needs no ground truth.

**Independent Test**: Start any OpMode with the option on and drive for a minute. Pull `RobotLogs/OdoCompare_<time>.csv`: it holds a constants header, one row per tick and event rows. Logcat holds `OdoCompare` lines at about 10 Hz.

**Acceptance Scenarios**:

1. **Given** the option on, **When** odometry ticks, **Then** each board read produces exactly one CSV row with the raw inputs, the three headings, the five poses, the tick interval and the board read time.
2. **Given** a Limelight rezero or a pose reset during the run, **When** it changes the match pose, **Then** an event row is written. MATCH moves, and BOARD and the three WHEEL poses do not.
3. **Given** the OpMode crashes or is stopped mid-run, **When** the file is pulled, **Then** every row written up to roughly the last flush is present. Lines are streamed out, not held in memory until the end.

---

### User Story 3 - Match OpModes are untouched (Priority: P1)

TeleOpRed and the autos don't pass the option. Their odometry tick does exactly what it does today: no hub gyro read, no estimator math, no comparison file or logcat output.

**Why this priority**: Match loop time must not degrade. The comparison is a measuring tool, not a match feature.

**Independent Test**: Run TeleOpRed before and after this change. The per-tick interval and board read time are the same within run-to-run noise, and no `OdoCompare` file appears.

**Acceptance Scenarios**:

1. **Given** an OpMode that doesn't pass the option, **When** it runs, **Then** no comparison object exists, the hub gyro isn't read, and nothing is logged under `OdoCompare`.
2. **Given** a test OpMode ran with the option on, **When** TeleOpRed runs next (no reboot), **Then** the option is off in TeleOpRed. Nothing carries over between OpModes.

---

### Edge Cases

- **Invalid board read** (failed integrity check or localizer not RUNNING): the estimators skip the sample and keep their last pose. The row is still written, marked invalid, so failures can be counted. The next valid sample integrates from the last valid one.
- **Hub gyro read fails** (exception or non-finite value): WHEEL_HUB holds its heading for that tick and the row marks hub invalid. The board path and the other estimators are unaffected.
- **Hub gyro yaw wraps at ±180°**: heading changes are wrapped, so a wrap is never a 360° jump.
- **The board's IMU heading jumps** (wrap, re-init): the change is wrapped the same way. Estimators take the reported heading change as-is, with no fallback (the comparison must show a bad source, not hide it).
- **Rezero or reset of the match pose**: logged as an event; only MATCH changes. The test OpMode's zero button is the only thing that resets the comparison estimators.
- **The file can't be created** (storage error): the comparison reports it on telemetry and logcat and keeps running the estimators. The odometry tick is never stopped by a logging failure.
- **Very slow tick** (a GC pause or storage stall): every tick interval is logged, so a long gap is visible rather than silently integrated.

## Requirements *(mandatory)*

### Functional Requirements

**Estimators**

- **FR-001**: Each tick with the option on, the comparison MUST compute the three headings (octo, hub, pod) and the five poses (BOARD, MATCH, WHEEL, WHEEL_HUB, WHEEL_OCTO) from one board read and the hub gyro read of the same tick.
- **FR-002**: All headings and poses MUST be expressed in the same convention as the match pose (same frame, same heading sign). This MUST be confirmed on the robot by a hand turn that moves all three headings the same way.
- **FR-003**: WHEEL, WHEEL_HUB and WHEEL_OCTO MUST use one shared dead-reckoning step, the algorithm of last year's `Odometry` WHEEL/WHEEL_IMU path:
  - forward motion from both parallel pods, weighted for where the tracking centre sits between them;
  - strafe from the perpendicular pod, corrected for its offset times the heading change;
  - arc correction;
  - rotation into the field frame by the previous heading.
  The three differ only in which heading source gives the heading change.
- **FR-004**: The dead-reckoning step MUST use this robot's geometry and scales (per-pod counts/mm, track width, pod offsets from the existing odometry configuration), not last year's drivetrain constants.
- **FR-005**: The dead-reckoning step MUST NOT apply any IMU-health fallback or blending. Each estimator shows its own source's behavior.
- **FR-006**: All comparison estimators MUST start at the OpMode's start pose. Only an explicit comparison reset (the test OpMode's zero) may move them. Rezeroes and resets of the match pose MUST NOT.
- **FR-007**: `CompareOdometryTest`'s private `LegacyOdometry` MUST be replaced by the shared step, so the algorithm exists once.

**Opt-in and loop time**

- **FR-008**: The comparison MUST be enabled per OpMode at odometry start, off by default. It MUST NOT be controlled by a value that survives from one OpMode to the next (such as a static Dashboard field).
- **FR-009**: The existing hub-gyro publishing switch MUST be folded into the same per-OpMode option. When the comparison is on, the hub gyro is read each tick. When it is off, it isn't read (unless another per-OpMode request asks for it).
- **FR-010**: With the option off, the odometry tick MUST do no extra hardware reads, no estimator math and no comparison output.
- **FR-011**: The comparison MUST run on the odometry thread right after the raw samples are published, so no sample is skipped.
- **FR-012**: Every row MUST carry the tick interval and the board read time, so the cost of the comparison can be measured on the robot.

**Output**

- **FR-013**: The comparison MUST write a CSV file `RobotLogs/OdoCompare_<time>.csv`. Lines MUST be streamed (written as they come, flushed periodically and at stop), never held in memory until the end.
- **FR-014**: The file MUST start with a header giving the constants in effect: per-pod counts/mm, track width, pod offsets, IMU heading scalar, frame flags, and the start pose.
- **FR-015**: Each tick row MUST hold:
  - sequence number and time;
  - board validity;
  - raw counts of the three pods;
  - octo heading and turn rate;
  - hub yaw, turn rate and validity;
  - board x/y;
  - the three headings;
  - the five poses;
  - tick interval and board read time.
- **FR-016**: Events (comparison reset, match-pose rezero or reset, test marks/TRIAL/CHECK) MUST be written as their own rows.
- **FR-017**: The comparison MUST also write to logcat under tag `OdoCompare`, in `key=value` form that the existing logcat grapher can plot. Tick lines are thinned to about 10 Hz (adjustable). Event lines are always written.
- **FR-018**: Comparison output MUST have its own on/off, independent of the general debug-logging flag, so turning debug logging off doesn't silently drop comparison data, and vice versa.

**Test OpMode**

- **FR-019**: `CompareOdometryTest` MUST keep its protocol (zero on the mark, TRIAL at return, CHECK at a second mark, still-robot gates) and record every estimator's error in TRIAL and CHECK rows.
- **FR-020**: Its telemetry MUST show the three headings, the four comparison poses and their spread (largest minus smallest) live.

### Key Entities

- **Tick sample**: one board read (pods, board gyro, board position, validity) plus the same tick's hub gyro read, its sequence number and time.
- **Heading estimate**: one of octo, hub, pod for a tick, in the match heading convention.
- **Pose estimate**: one of BOARD, MATCH, WHEEL, WHEEL_HUB, WHEEL_OCTO for a tick.
- **Event**: reset, rezero, mark, TRIAL or CHECK, with time and the poses at that moment.
- **Run file**: the constants header, tick rows and event rows of one OpMode run.

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001**: After one test lap, the team has every pose's x/y/heading error and every heading's error at the mark, from a single lap.
- **SC-002**: After any opted-in run, the team can plot how far each method drifted from the others over the whole run, from the pulled file alone.
- **SC-003**: Match OpModes' tick interval is unchanged (same within run-to-run noise) compared with before this feature.
- **SC-004**: With the comparison on, its extra tick time is known from the logged numbers. It is small enough that the board pose's own behavior in that run is unchanged (BOARD and MATCH match what a comparison-off run would show).
- **SC-005**: The shared dead-reckoning step agrees with the existing `LegacyOdometry` math (fallback disabled) to within 1e-9 on recorded or synthetic input.
- **SC-006**: In desk tests, the step gives the expected result for a straight push (distance correct, no heading change), a pure spin (pod heading equals the turn, near-zero translation) and a constant arc.
- **SC-007**: The number of Octo test OpModes does not grow.

## Assumptions

- **Hub gyro cost:** reading it every tick costs an I2C transaction. That is accepted for opted-in runs. Whether it can be thinned is decided from the measured cost (FR-012), not assumed.
- **Pod geometry:** the existing `OctoConfig` values (per-pod counts/mm, track width, pod offsets) are taken as-is; this feature does not recalibrate them.
- **Known prior issue:** spec 003 noted a 2026-12-11 `CompareOdometryTest` log where the legacy estimate was thousands of mm off with the robot still. The plan must find the cause before reusing that OpMode's code paths; it may be the fallback logic this spec removes, or a start/reset bug.
- **Ground truth:** only the taped marks in the test OpMode. Vision is not used as truth.
- **Out of scope:**
  - changing the match pose or what match odometry uses;
  - sensor fusion;
  - automatically picking a winning method;
  - changing `OctoConfig` constants;
  - offline (Python) analysis.
- Related specs: 003 (estimators designed, never built; its protocols beyond the tape-mark lap are not part of this spec), 004 (raw slots), 005 (producer), 007 (Limelight rezero, which this spec logs as events).
