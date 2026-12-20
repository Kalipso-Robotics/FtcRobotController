# Feature Specification: Raw Sensor Producer

**Feature Branch**: `005-raw-sensor-producer` (spec directory only; work stays on `master`)

**Created**: 2026-12-19

**Status**: Draft

**Input**: User description: "Write the producer spec first": fill the SharedData raw sensor slots from spec 004 on the match odometry thread, so spec 006 (CalibrateOdometryPods) and spec 003's estimators have data to read. Scope comes from spec 004's follow-up list (plan.md, "Follow-ups"), corrected against the code on 2026-12-19.

## Background

Spec 004 added four raw slots to SharedData: pod counts, the OctoQuad's gyro, the OctoQuad's own position output, and the Control Hub gyro. Nothing writes them yet, so they always read as empty. Spec 006's first task checks for a writer and stops when it finds none.

Today the match odometry (`OctoQuadOdo`) reads only the board's localizer block. It never reads the pod counts. It converts the block to the robot frame and keeps copies of board facts in three other places:
- the raw-IMU field of its pose history;
- the board pose fields on its diagnostic `Tick`;
- an invalid-read counter in SharedData.

This feature makes the odometry thread the one writer of the raw slots. It switches to the board's combined read (localizer block plus all encoder counts in one transaction), publishes the three board slots on every read, and optionally publishes the hub gyro. The pose math, and therefore match behavior, does not change.

## User Scenarios & Testing *(mandatory)*

### User Story 1 - Every odometry read publishes the board's raw facts (Priority: P1)

A consumer (the calibration tool, a benchmark estimator, a test OpMode) reads pod counts, the board gyro and the board position from SharedData, without touching the hardware, while the match odometry keeps running unchanged.

**Why this priority**: This is the whole point of the feature. Spec 006 can't be built until it holds.

**Independent Test**: A desk test feeds recorded board blocks through the mapping and checks the three samples. On the robot, the existing SharedData test OpMode shows the three slots updating, with matching `seq`.

**Acceptance Scenarios**:

1. **Given** odometry is running after Start, **When** one board read completes, **Then** the pod-counts, board-gyro and board-position slots each hold a new sample with the same `seq` and the same `tNanos`, and `seq` is exactly one more than the previous read's.
2. **Given** a read, **When** the samples are published, **Then** the values are exactly what the board reported: counts from the ports named in OctoConfig for X, Y and X2; heading and turn rate as reported; position and velocity in whole mm in the board frame. No counts-per-mm, mirroring or frame conversion is applied.
3. **Given** a read where the encoder block fails its CRC but the localizer block is good, **When** it is published, **Then** pod counts are marked invalid, the two localizer slots are valid, and the pose updates exactly as it does today.
4. **Given** a read where the localizer block is invalid (bad CRC or status not RUNNING), **When** it is published, **Then** the board-gyro and board-position samples are marked invalid, the pose holds its last value as it does today, and the invalid-read counter goes up by one. Pod counts are still valid or invalid by their own CRC.
5. **Given** any read, valid or not, **When** it completes, **Then** it is published and `seq` advances. A consumer can tell a skipped read from a bad read.

---

### User Story 2 - Each OpMode starts with clean raw slots (Priority: P1)

Raw slots never show the previous OpMode's data, whether the new OpMode starts fresh or reuses auto's odometry to carry the pose into TeleOp.

**Why this priority**: The calibration tool and any estimator trust that a sample came from this run. A leftover sample from auto would pass every check and give a wrong number.

**Independent Test**: Read the start path. The raw reset is its first statement, on both the fresh and the reuse path, before the odometry instance is created or reused and before the thread starts.

**Acceptance Scenarios**:

1. **Given** any call to start odometry, fresh or reuse, **When** it runs, **Then** the raw slots are reset to empty before anything else happens.
2. **Given** odometry has started but the OpMode hasn't reached Start, **When** a consumer reads the raw slots, **Then** they are empty. The calibration read that happens while the board is first set up does not publish.
3. **Given** auto handed its odometry to TeleOp, **When** TeleOp's first read publishes, **Then** its `seq` is higher than any sample auto published (seq keeps counting within one odometry instance; consumers still never compare seq across a reset).

---

### User Story 3 - The extra read cost is measured before it reaches a match (Priority: P2)

Darren can see whether the combined read slows the odometry loop, using a number he already logs.

**Why this priority**: The combined read moves more bytes over I2C on every tick. Spec 004 recommended "measure first". The loop rate matters for the pose, but a small cost is expected and acceptable.

**Independent Test**: Run the existing SharedData test OpMode for the same drive on the build before this change and the build after it, and compare its logged read time and tick interval.

**Acceptance Scenarios**:

1. **Given** the before and after logs, **When** the median read time is compared, **Then** the increase is 2 ms or less. If it is more, the change is reported to Darren before any match use.
2. **Given** the change, **When** the diagnostic tick is logged, **Then** read time and tick interval are still there (they measure cost; they are not board facts).

---

### User Story 4 - The hub gyro is published when asked for (Priority: P2)

With one config switch, the odometry thread also reads the Control Hub gyro on each tick and publishes it, for estimators that compare the two gyros.

**Why this priority**: Spec 003 wants it; spec 006 doesn't use it. It adds a second device read to the odometry thread while field-oriented drive reads the same gyro from the main thread, so it starts switched off.

**Independent Test**: With the switch off, the hub-gyro slot stays empty and nothing extra is read. With it on, the slot updates each tick with its own `seq`.

**Acceptance Scenarios**:

1. **Given** the switch is off (the default), **When** odometry runs, **Then** the hub gyro is never read by the odometry thread and its slot stays empty.
2. **Given** the switch is on, **When** a tick completes, **Then** the hub-gyro slot holds yaw and yaw rate as the hub reports them, with its own `seq` and the read time.
3. **Given** the switch is on and the hub read throws or returns a non-finite value, **When** that happens, **Then** an invalid hub sample is published, the error is logged, and the board read and pose are unaffected.

---

### User Story 5 - Each board fact has one home (Priority: P3)

A reader looking for the board heading or board position finds it in exactly one place: the raw slots.

**Why this priority**: Duplicate copies drift apart and confuse debugging, but none of them is wrong today, so this comes last.

**Independent Test**: Search the code. The OctoQuad odometry no longer writes the raw-IMU field, the diagnostic tick no longer carries board pose, and the one OpMode that read those tick fields now reads the raw slots and labels them as board frame.

**Acceptance Scenarios**:

1. **Given** the OctoQuad odometry, **When** it updates its pose history, **Then** it no longer writes the raw-IMU field. Wheel odometry still does, and the pose-history class is unchanged.
2. **Given** the diagnostic tick, **When** it is created, **Then** it carries count, pose, interval and read time, but no board pose.
3. **Given** the SharedData test OpMode, **When** it shows board values, **Then** it reads them from the raw slots and labels them as raw board frame, so their meaning doesn't silently change from robot frame.

### Edge Cases

- **Wheel odometry selected** (OctoQuad switched off in config): the board slots stay empty; nothing in this feature runs on that path.
- **Board missing at init**: unchanged; odometry fails at init as today, and the slots stay empty.
- **Encoder CRC fails on every read** (for example a loose cable): pod counts are always invalid, the pose is unaffected, and a consumer such as the calibration tool rejects its trials.
- **Exception inside one tick**: the thread already catches and continues; a half-finished tick publishes either all three board samples or none.
- **Hub switch on but no hub gyro handed to odometry**: no hub read, slot stays empty, one log line.
- **Reuse path after a reset**: the first sample after Start has a `seq` that continues from the previous OpMode's; the reset still made the slots empty in between.

## Requirements *(mandatory)*

### Functional Requirements

- **FR-001**: The match OctoQuad odometry MUST read the localizer block and all encoder counts in one combined board read per tick, replacing the localizer-only read.
- **FR-002**: Every completed board read after Start MUST publish one pod-counts, one board-gyro and one board-position sample, all with the same `seq` and `tNanos`. `seq` starts at 1 for a new odometry instance and goes up by exactly 1 per read.
- **FR-003**: Published values MUST be raw per spec 004 FR-005. Pod counts come from the X, Y and X2 ports named in OctoConfig, never from hard-coded port numbers.
- **FR-004**: Pod counts MUST be valid exactly when the encoder block's integrity check passes. The board-gyro and board-position samples MUST be valid exactly when the localizer block's integrity check passes and its status is RUNNING.
- **FR-005**: Invalid reads MUST be published (marked invalid), not skipped.
- **FR-006**: The pose computation, the hold-on-invalid behavior and every existing SharedData estimate write MUST be unchanged. Pose validity depends only on the localizer block; an encoder-block failure never holds the pose.
- **FR-007**: Mapping a board read to the three samples MUST be testable on the desk without the board.
- **FR-008**: The start-odometry path MUST reset the raw slots as its first action, on both the fresh and the reuse path, before the odometry instance is created or reused and before the odometry thread starts. This is the one documented write from outside the odometry thread (spec 004 FR-013).
- **FR-009**: The read made while the board is first configured and calibrated MUST NOT publish. Raw slots fill only from ticks after Start.
- **FR-010**: A config switch, off by default, MUST control whether the odometry thread reads and publishes the hub gyro. When on, each tick publishes one hub sample with its own `seq`; a failed or non-finite read publishes an invalid sample and never disturbs the board read or the pose.
- **FR-011**: The diagnostic tick MUST keep its read-time and tick-interval values and MUST drop its board-pose values.
- **FR-012**: The OctoQuad odometry MUST stop writing the pose history's raw-IMU field. The pose-history class and the wheel odometry MUST NOT change.
- **FR-013**: The invalid-read counter MUST stay, and keep counting invalid localizer reads as today. It is a running total, which the latest-only raw slots can't reproduce, and four autos plus two diagnostic tools log it.
- **FR-014**: Every OpMode that read the dropped tick fields MUST read the raw slots instead and label the values as raw board frame.
- **FR-015**: No Gradle change, no OctoConfig change, no board flash write.

### Key Entities

- **Board read**: one combined transaction returning the localizer block and the encoder block. It is the unit that gets one `seq`.
- **Raw samples**: the four sample types from spec 004 (pod counts, board gyro, board position, hub gyro). Unchanged by this feature.
- **Diagnostic tick**: the odometry thread's per-tick record for cost and timing. Loses its board-pose fields.
- **Invalid-read counter**: running total of invalid localizer reads. Unchanged.

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001**: Desk tests cover the read-to-samples mapping: a good read, an encoder-only failure, a localizer-only failure, a not-RUNNING status, the port mapping, and shared `seq`/`tNanos`. All pass.
- **SC-002**: Spec 006's producer gate (a search for a non-test writer of the pod-counts and board-gyro slots) finds one.
- **SC-003**: On the robot, median odometry read time rises by 2 ms or less against a pre-change baseline for the same drive. If no pre-change measurement exists (the measuring OpMode was disabled in the deployed build), the post-change median is recorded and judged with Darren against the loop budget.
- **SC-004**: On the robot, during a 30-second drive in the SharedData test OpMode, the board slots read with matching `seq`, and over the run the rise in `seq` equals the rise in valid ticks plus the rise in the invalid-read counter, within ±2 reads because each row samples the counters at slightly different moments (every read accounted for).
- **SC-005**: The full non-sim desk test run shows only the 22 failures recorded in spec 004, and the existing raw-layer tests still pass.
- **SC-006**: The diff touches no pose-math line in the OctoQuad odometry; a reviewer can confirm this by reading it.

## Assumptions

- **Measure first, no switch for the board read.** The combined read is always on. If SC-003 fails, the fix is reported and decided with Darren; a second code path behind a switch is not built in advance.
- **Hub gyro starts off.** Spec 006 doesn't need it; spec 003 can turn it on and measure.
- **The hub gyro module is already passed to the start-odometry call** by every caller today; the OctoQuad path simply keeps a reference to it.
- **`seq` continues across an auto-to-TeleOp reuse** rather than restarting, so a consumer never sees two different samples with the same `seq` in one odometry instance's life.
- **Robot steps are run by Darren**, including capturing the pre-change baseline with the SharedData test OpMode before this change is deployed.
- **Spec 006 points back.** Creating this spec moved the active spec-kit feature to 005; it must be pointed back to 006 before implementing 006.
- **Out of scope:** other test OpModes that read the board themselves (they move to the raw slots in a later consumer change), field-oriented drive reading the hub slot, and any change to wheel odometry.
