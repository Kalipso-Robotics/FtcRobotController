# Feature Specification: Shared Raw Sensors

**Feature Branch**: `004-shared-raw-sensors` (spec directory only; work stays on `master`)

**Created**: 2026-12-19

**Status**: Draft

**Input**: User description: "Publish raw odometry sensor facts (all three pod counts, the OctoQuad's gyro, the OctoQuad's own position output, the Control Hub gyro) into SharedData as a clean single source of truth, so any consumer can run its own algorithm. SharedData architecture only; wiring a producer is a follow-up." (Design agreed with Darren on 2026-12-19, after the odometry drift investigation and spec 003.)

## Background

Everything shared about localization today is *derived*: the pose slot, the pose history and the velocity all come out of one algorithm, inside the match odometry. The raw inputs never leave it:
- the pod counts are never read;
- the board's localizer block is converted and thrown away;
- the Control Hub gyro is read privately by field-oriented drive.

As a result, every test OpMode that wants raw data talks to the board itself; there are six such OpModes. And no second algorithm (spec 003's estimators B, C and D, or a future fused odometry) can run beside the match one.

This feature adds a **raw layer** to SharedData. The raw layer holds four kinds of sensor fact, each in its own slot, kept apart from the existing **estimate layer** (pose and pose history), which is unchanged. It defines the slots and their contract only. Nothing writes to them yet, so match behavior cannot change.

## User Scenarios & Testing *(mandatory)*

### User Story 1 - A consumer reads raw facts without touching hardware (Priority: P1)

A developer writing a new estimator (for example spec 003's three-pod estimator B) reads pod counts and gyro heading from SharedData. They never open the board, never need a null check, and never see a value that mixes two different reads.

**Why this priority**: This is the whole point of the layer. If consumers still have to read hardware or defend against half-written data, the layer has failed.

**Independent Test**: A unit test publishes samples into each slot and reads them back. The test then confirms that every value is exactly what was published, and that a held sample cannot change.

**Acceptance Scenarios**:

1. **Given** no sample has ever been published, **When** a consumer reads any of the four slots, **Then** it gets a valid-flagged-false "empty" sample with sequence 0, not nothing.
2. **Given** a sample was published, **When** a consumer reads it and the writer then publishes a newer one, **Then** the sample the consumer already holds is unchanged.
3. **Given** a writer publishes a new sample while a consumer is reading, **When** the consumer reads, **Then** every field it sees comes from the same publish, either all old or all new.

---

### User Story 2 - A consumer matches facts from the same instant (Priority: P1)

Estimators that combine pod counts with board gyro heading (spec 003's C and D) need both from the *same* board read. A consumer reads the pod-count slot and the board-gyro slot and can tell whether they came from the same read.

**Why this priority**: Splitting the facts into separate slots is only safe if the "same instant" information survives the split. Without it, an estimator could pair counts from one tick with heading from the next.

**Independent Test**: A unit test publishes one read's worth of samples, and the three board slots carry the same sequence number. It then publishes the next read and checks that the sequence advanced in all three.

**Acceptance Scenarios**:

1. **Given** one board read published into pod counts, board gyro and board position, **When** a consumer compares their sequence numbers, **Then** all three are equal.
2. **Given** the Control Hub gyro is published separately, **When** a consumer wants to pair it with a board read, **Then** it matches by timestamp: the hub gyro has its own sequence numbers, and they are not comparable with the board's.

---

### User Story 3 - OpMode start leaves no stale raw facts (Priority: P2)

When an OpMode starts with a fresh odometry, the raw layer starts empty. A benchmark run followed by TeleOp, with no auto between them, must not hand TeleOp the benchmark's last counts.

**Why this priority**: Spec 003 found that carried state between OpModes already causes false jumps. A new shared layer must not add another source of it.

**Independent Test**: A unit test publishes samples, calls the raw-layer reset, and confirms that all four slots read as empty again.

**Acceptance Scenarios**:

1. **Given** all four slots hold samples, **When** the raw-layer reset runs, **Then** all four read as empty (valid false, sequence 0).
2. **Given** the reset has run, **When** a later OpMode reads the raw layer before any new publish, **Then** all four slots are empty. (Wiring the reset into the odometry start path, both fresh and reusing auto's pose, comes with the producer follow-up; see FR-013.)

---

### User Story 4 - Existing pose consumers are unaffected (Priority: P1)

Drive, path following, the turret, the shooter-on-the-move solver and odometry resets keep working exactly as before.

**Why this priority**: This is a foundation change merged to master with no robot time scheduled. It must be provably inert.

**Independent Test**: All existing unit tests pass unchanged, and the estimate-layer API has no changed signatures.

**Acceptance Scenarios**:

1. **Given** this feature is merged, **When** the existing unit tests run, **Then** all pass with no edits to them.
2. **Given** this feature is merged, **When** the match OpModes run, **Then** nothing reads or writes the raw slots and every existing SharedData accessor behaves as before. No match-path file is changed.

### Edge Cases

- **A reading consumer holds a sample across many ticks:** it keeps the exact sample it read. It sees newer data only by reading again.
- **The writer publishes a sample marked invalid** (failed integrity check, or the board not RUNNING): the invalid sample is published, replacing the previous one, so consumers can count failures. It is never silently skipped, and consumers decide whether to use it.
- **A board read where the encoder block is good but the localizer block failed its check, or the reverse:** each slot carries its own validity, so the good block is still usable.
- **The board's sequence counter is reused after a reset:** after a reset, sequence numbers start again above 0. Consumers must not compare sequences across a reset; the reset itself marks the boundary.
- **The hub gyro and the board are read at different rates:** the slots are independent, so one updating more often than the other is normal and not an error.
- **Somebody publishes from a second thread:** that's outside the contract (single writer). The spec makes the rule explicit; it isn't enforced at run time.

## Requirements *(mandatory)*

### Functional Requirements

**Slots**

- **FR-001**: SharedData MUST provide four raw slots, each holding the latest sample of one kind of fact:
  - **PodCounts**: raw integer counts of the right parallel pod (port 0, "x"), the perpendicular pod (port 1, "y") and the left parallel pod (port 2, "x2").
  - **OctoImu**: the board gyro's heading (radians) and turn rate (radians per second), as the board's localizer reports them.
  - **OctoLocalizer**: the board's own position output: localizer status, x and y (mm), and x and y velocity (mm/s). It does **not** include heading.
  - **HubImu**: the Control Hub gyro's yaw (radians) and yaw rate (radians per second).
- **FR-002**: Every sample MUST carry a sequence number, a capture timestamp and a validity flag, along with its facts.

**Source-of-truth rules**

- **FR-003 (immutable)**: A published sample MUST NOT change after it is published. A new value is published as a whole new sample, replacing the old one in one step. Consumers can never see a mix of two samples.
- **FR-004 (one home)**: Each fact MUST live in exactly one slot. Board heading lives only in OctoImu. Pod counts live only in PodCounts.
- **FR-005 (raw means raw)**: Slots MUST hold values as the hardware reports them, with no counts-per-mm, scale factor or frame conversion applied in SharedData. The spec records what the hardware has already applied before we see the values:
  - **Pod counts:** encoder directions are applied on the board.
  - **OctoImu heading:** already multiplied on the board by the heading scalar. It is in the board's frame (counter-clockwise positive), not the robot frame (clockwise positive).
  - **OctoLocalizer:** board frame (y left), whole millimetres.
  - **HubImu yaw:** the hub's own convention (counter-clockwise positive).
- **FR-006 (same-read matching)**: Samples published from one board read MUST share one sequence number across PodCounts, OctoImu and OctoLocalizer. HubImu MUST have its own independent sequence numbers.
- **FR-007 (one clock)**: All timestamps MUST use the same monotonic clock as the existing pose history, so raw samples and poses can be lined up.
- **FR-008 (never empty-handed)**: Before the first publish and after a reset, each slot MUST hold an "empty" sample: validity false, sequence 0, all facts zero. A read MUST never return nothing.
- **FR-009 (single writer)**: Each slot has exactly one writer (the odometry thread, once a producer is wired). This is a documented contract, not a run-time check.
- **FR-010 (validity per block)**: PodCounts validity MUST mean "the encoder block passed its integrity check". OctoImu and OctoLocalizer validity MUST mean "the localizer block passed its integrity check and the localizer is RUNNING". HubImu validity MUST mean "the read completed and returned finite values".
- **FR-011 (invalid samples are published)**: A writer MUST publish invalid samples too, not skip them, so consumers can count failures.

**Reset**

- **FR-012**: SharedData MUST offer one raw-layer reset that returns all four slots to empty.
- **FR-013**: The raw-layer reset MUST be safe to call at any time, and MUST be documented as belonging at the start of odometry **every time**, including when the previous OpMode's odometry is reused to carry the pose over from auto to TeleOp. Raw facts are per-read and get republished on the first new read, so resetting them never loses information. **Calling it from the odometry start path is part of the producer follow-up, not this feature.** Until a producer exists nothing writes the slots, so there's nothing stale to clear. The reset is a write, so the producer spec must also place it before the odometry thread starts, to keep the single-writer rule (FR-009) intact.

**Scope guard**

- **FR-014**: This feature MUST NOT change the existing estimate layer (pose slot, pose history, velocity, position map) or any existing accessor's behavior, and MUST NOT add a producer. Nothing on the match path writes the raw slots.

### Key Entities

- **PodCounts sample**: sequence, timestamp, valid, and the counts x, y and x2 (whole numbers).
- **OctoImu sample**: sequence, timestamp, valid, heading and turn rate.
- **OctoLocalizer sample**: sequence, timestamp, valid, status, x, y, x velocity and y velocity.
- **HubImu sample**: sequence, timestamp, valid, yaw and yaw rate.
- **Raw layer**: the four slots together, with one reset. It is separate from the **estimate layer** (pose, pose history, velocity), which holds algorithm outputs.

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001**: A consumer can read all four slots with zero null checks, in any OpMode, at any time.
- **SC-002**: In tests, no consumer ever observes a sample whose fields come from two different publishes.
- **SC-003**: A consumer can decide whether two board samples came from the same read using only their sequence numbers.
- **SC-004**: 100% of existing unit tests pass with no edits (excluding the laptop simulation, which the team does not use), and no existing SharedData accessor changes signature.
- **SC-005**: After the raw-layer reset, all four slots read as empty. A test proves this.
- **SC-006**: The follow-up producer work needs no change to the slot shapes defined here. Spec 003's estimators A–D can all be computed from these four slots plus constants.

## Assumptions

- **Producer wiring is a separate follow-up feature.** That covers switching the match odometry to the combined pose-plus-encoder board read, and reading the hub gyro on the odometry thread. That follow-up also decides how the extra read cost reaches matches (always on, behind a flag, or measured first; measured first is the recommendation).
- **Pod velocities are left out.** The board also reports per-pod velocities. They're left out until a consumer needs them, and adding them later is a new field, not a reshaped slot.
- **Frame conversion stays with consumers.** Turning board-frame values into the robot frame, or counts into millimetres, uses existing helpers and constants (OctoConfig, which is protected and not changed here).
- **The hub gyro's existing users are unchanged.** It stays as it is today (field-oriented drive reads it directly) until the follow-up decides whether they should read the HubImu slot instead.
- **Port mapping:** port 0 = right parallel pod, port 1 = perpendicular pod, port 2 = left parallel pod, matching the current configuration.
- **Constraints:**
  - no Gradle edits;
  - no laptop simulation;
  - OctoConfig is not edited;
  - work stays uncommitted on master.
