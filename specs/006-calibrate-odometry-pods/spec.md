# Feature Specification: Calibrate Odometry Pods

**Feature Branch**: none. Work happens on master, uncommitted; Darren owns git.

**Created**: 2026-12-19

**Status**: Draft

**Input**: User description: "Principled, game-like calibration program (calibrateOdometryPods) to re-verify each odometry constant: counts per mm for each pod, track width and the IMU heading scalar. Dpad selects the task, with an ASCII gamepad visual; A and B start and stop each test; simple telemetry shows the error and the calculated numbers per task; a final screen shows all values. Pressing A many times must only re-zero and never break a trial. Precise enough that one session gives the correct values, without being overcomplicated, following the official approach and industry practice. Replaces the existing calibration OpModes."

## Context

The odometry constants (`COUNTS_PER_MM_X`, `COUNTS_PER_MM_X2`, `COUNTS_PER_MM_Y`, `TRACK_WIDTH_MM`, `IMU_HEADING_SCALAR`) are spread across four calibration programs today:
- OctoStartup handles signs.
- OctoTune is the older flow, with a known fixed-distance flaw.
- OctoGroundTruthCpm handles counts per mm.
- OctoGroundTruthSpin handles the scalar and track width.

Each program reads the OctoQuad privately.

This feature replaces all four with one program. It reads only the shared raw sensor facts from spec 004, which the producer feature (spec 005) publishes. The procedures follow the official OctoQuad Localizer Quickstart (2025-03-01) and its HeadingScalarCalibrator and DeadwheelCalibrator samples:
- Counts per mm come from an empirical push over a long, taped distance.
- The heading scalar is 2π·N divided by the measured heading over N full turns against a fixed edge, after the IMU has calibrated and settled for 10 s.
- Samples that fail the integrity check are discarded.

All motion is by hand. No accept gate relies on the operator moving exactly.

## User Scenarios & Testing *(mandatory)*

### User Story 1 - Safe, predictable task flow (Priority: P1)

The operator picks a task from a menu with the dpad and opens it with A. Inside a task, every trial follows the same loop:
1. Place the robot at the mark.
2. Press A to zero and start.
3. Move the robot by hand.
4. Press B to stop.
5. For a push, press A to accept the clean 72 in preset (3 field tiles). Use the dpad only if the push missed the mark.
6. See the result.

Pressing A any number of times while placing or moving only re-zeroes. It never records, counts, or corrupts a trial. Y undoes the last accepted trial. B on a result screen returns to the menu.

**Why this priority**: The session happens once, on a field, with a student at the controls. A flow that can silently record a wrong trial makes every number after it untrustworthy.

**Independent Test**: Feed scripted button sequences to the flow with no robot attached. Verify the state reached and the trial list after each press.

**Acceptance Scenarios**:

1. **Given** a task in READY, **When** A is pressed, **Then** the baseline is captured, the task is RUNNING, and the trial count is unchanged.
2. **Given** a task in RUNNING, **When** A is pressed again, any number of times, **Then** the baseline is re-captured each time, the task stays RUNNING, and nothing is recorded.
3. **Given** a push task in RUNNING, **When** B is pressed, **Then** the task asks for the taped distance and nothing is recorded yet.
4. **Given** the distance screen on a new trial, **Then** it shows the 72 in preset, never the previous trial's adjusted value. **When** A is pressed twice fast, **Then** exactly one trial is recorded.
5. **Given** the distance screen after at least one dpad press on this trial, **When** A is pressed, **Then** the trial is evaluated and the result screen shows accepted or rejected, with reasons.
6. **Given** the distance screen, **When** B is pressed, **Then** the trial is discarded and the task returns to READY.
7. **Given** a result screen, **When** A is pressed, **Then** the task goes to READY for another trial. A further A press zeroes and starts it, per scenario 1.
8. **Given** a task with no accepted trials, **When** Y is pressed, **Then** nothing changes. **Given** one or more accepted trials, **When** Y is pressed on the result screen, **Then** only the last accepted trial is removed.
9. **Given** READY or a result screen, **When** B is pressed, **Then** the menu is shown, with every task's trials kept.
10. **Given** any screen, **When** a button is held down, **Then** it counts as one press.

---

### User Story 2 - Counts per mm for every pod from long pushes (Priority: P1)

The operator pushes the robot straight forward (X and X2 in one push) or straight left (Y). The push runs along a wall over at least 48 in, measured mark-to-mark on the robot body with a tape. After 3 or more accepted trials per axis, the program shows the measured value for each pod with its uncertainty, compares it with the current constant, and gives a verdict.

**Why this priority**: Counts per mm scale every millimetre of travel. A 1% error is 20 mm over a 2 m path, which is almost half of the 50 mm target.

**Independent Test**: Feed recorded or synthetic pod counts and distances. Check the computed values, each gate, and the statistics.

**Acceptance Scenarios**:

1. **Given** an X push trial of 72 in with clean data, **When** it is accepted, **Then** separate counts-per-mm values for X and X2 are recorded from the same push.
2. **Given** a push where the heading changed by more than the allowed amount, **When** it is evaluated, **Then** it is rejected with the reason "robot turned".
3. **Given** a push where the perpendicular pod moved more than the allowed fraction of the distance, **When** it is evaluated, **Then** it is rejected with the reason "push not straight".
4. **Given** an X push where X and X2 disagree by more than the allowed amount, **When** it is evaluated, **Then** it is rejected with the reason "pods disagree: twist or slip".
5. **Given** a distance under 48 in, **When** A is pressed on the distance screen, **Then** the trial is not accepted and the minimum is shown.
6. **Given** a computed value more than 3% away from the pod's theoretical value, **When** it is evaluated, **Then** it is rejected with the reason "check pod or tape".
7. **Given** 3 or more accepted trials whose uncertainty is within the target, **When** the task's result screen is shown, **Then** each pod shows mean, spread, uncertainty, and a verdict: KEEP when the current constant lies inside the uncertainty interval, otherwise CHANGE with the new value.

---

### User Story 3 - IMU heading scalar and track width from hand spins (Priority: P1)

The operator holds the robot square against a wall and turns it 5 or more full turns in place until it is square against the same wall again. The program gets the true angle from the whole number of turns and uses the IMU only for direction and fine count. From that it computes the IMU heading scalar and the distance between the two parallel pods. Spins are needed in both directions.

**Why this priority**: The scalar sets every heading reading, and heading error turns into position error that grows with distance travelled. Track width is the independent heading cross-check.

**Independent Test**: Feed synthetic heading and pod-count streams for clean and faulty spins. Check turn counting, scalar, track width and every gate.

**Acceptance Scenarios**:

1. **Given** the IMU has been RUNNING and still for less than 10 s, **When** A is pressed in the spin task, **Then** no trial starts and a countdown is shown.
2. **Given** a spin of 10 turns where the reported heading is within 0.1 turn of 10, **When** B is pressed, **Then** the trial is accepted with N = 10. The scalar is the current scalar × 2π·10 / reported heading, and the track width is the difference in the two parallel pods' travel divided by 2π·10.
3. **Given** a spin whose reported turns are more than 0.1 turn from a whole number, **When** evaluated, **Then** it is rejected with the reason "not square to the wall".
4. **Given** fewer than 5 turns, **When** evaluated, **Then** it is rejected with the reason "too few turns".
5. **Given** a spin with a heading jump between consecutive valid samples larger than a quarter turn, **When** evaluated, **Then** it is rejected with the reason "data gap".
6. **Given** a computed scalar outside 0.9 to 1.1, or a track width outside 100 to 250 mm, or parallel pods that did not move in opposite directions, **When** evaluated, **Then** it is rejected with the reason.
7. **Given** 3 or more accepted spins including at least one clockwise and one counter-clockwise, **When** results are shown, **Then** the scalar is the average of the clockwise mean and the counter-clockwise mean, with its uncertainty and verdict.
8. **Given** accepted spins but no ready counts-per-mm result from this session, **When** track width is shown, **Then** it uses the current constants and says so.

---

### User Story 4 - Sign and wiring check (Priority: P2)

Before any measurement, the operator makes three gestures in any order, pressing A to re-zero between them:
- push forward;
- turn left;
- slide left.

The program reports each pod direction and the IMU direction as OK or wrong, and names the constant to change.

**Why this priority**: A reversed pod produces negative or nonsense numbers in every later task. It is quick to check and stops a wasted session.

**Independent Test**: Feed synthetic gestures with correct and reversed signs.

**Acceptance Scenarios**:

1. **Given** a forward push of 100 mm or more with little turning, **When** it is seen, **Then** X and X2 are each reported OK if they counted up, otherwise "reversed", naming the INVERT constant.
2. **Given** a left turn of 45° or more, **When** it is seen, **Then** the IMU is OK if the heading increased, otherwise reported as reversed.
3. **Given** a left slide of 100 mm or more with little turning or forward motion, **When** it is seen, **Then** Y is OK if it counted up, otherwise reported as reversed, naming the INVERT constant.
4. **Given** any sign reported wrong, **When** the menu is shown, **Then** the measurement tasks show a warning that results will be invalid until it is fixed.

---

### User Story 5 - Final summary ready to paste (Priority: P2)

A summary screen lists every constant with:
- current value;
- measured value;
- trial count and spread;
- uncertainty;
- verdict (KEEP, CHANGE, or MORE TRIALS).

Each line is formatted like the dated comments in OctoConfig. The whole session, including every trial and rejection, is also written to a log file on the robot.

**Why this priority**: The session ends with numbers a person copies into OctoConfig by hand. They must be complete, dated, and traceable to trials.

**Independent Test**: Build a session from synthetic trials. Check the summary lines and the log rows.

**Acceptance Scenarios**:

1. **Given** a constant with fewer than 3 accepted trials, or uncertainty above its target, **When** the summary is shown, **Then** its verdict is MORE TRIALS and it is not shown as ready to paste.
2. **Given** a ready constant, **When** the summary is shown, **Then** its line reads as constant name, value, and a comment with today's date, the program name, and each trial's value.
3. **Given** any accepted or rejected trial, **When** it is evaluated, **Then** a log row is written with the task, inputs, outcome and reasons.

---

### User Story 6 - Retire the old calibration programs (Priority: P3)

After Darren runs the new program on the robot and its values agree with the current constants, OctoTune, OctoGroundTruthCpm, OctoGroundTruthSpin and OctoStartup are removed. Agreement means each value is within its uncertainty, or any difference is explained.

**Why this priority**: One tool and one procedure. It depends on a robot session, so it comes last.

**Independent Test**: The project builds and all non-sim tests that passed before still pass after removal. No remaining code refers to the removed programs.

**Acceptance Scenarios**:

1. **Given** Darren's robot run confirmed agreement, **When** the old programs are removed, **Then** the build passes and the same tests pass.
2. **Given** OctoConfig comments that name the removed programs, **When** they are removed, **Then** the stale references are reported to Darren and not edited, because OctoConfig is protected.

### User Story 7 - Tracking-centre offsets from 180° flips (Priority: P2)

The operator seats the robot in a taped footprint outline (or tight in a field corner), presses A, turns it 180° on the floor without lifting it, re-seats it in the same outline, and presses B. The footprint centre ends where it started, so any movement in the board's reported position is twice the tracking-centre offset error. That holds whatever path the robot took. After 3 or more flips the program gives TCP_OFFSET_MM_X and TCP_OFFSET_MM_Y with uncertainty and a verdict, and shows track/2 from SPIN next to TCP_OFFSET_MM_Y as a cross-check. This replaces the 2026-12-10 CompareOdometry flip procedure. Hand spins are not used, because their offsets depend on the pivot.

**Why this priority**: the offsets only matter while turning. They are measured after SPIN, since a heading scalar error leaks into the result.

**Independent Test**: feed a simulated flip in board frame, with a known true pod position and a known wrong offset, and check that the recovered offsets equal the true ones. A correctly set offset gives zero correction.

**Acceptance Scenarios**:

1. **Given** a flip whose reported rotation is within 2° of 180°, **When** B is pressed, **Then** the trial is accepted and both offsets are recorded.
2. **Given** a reported rotation more than 2° from 180°, **When** B is pressed, **Then** the trial is rejected with "not a 180 flip: re-seat".
3. **Given** a correction larger than 100 mm, **Then** the trial is rejected with "check outline or offsets".
4. **Given** no valid board position, **When** A is pressed in READY, **Then** the trial does not start and a message says why.

### Edge Cases

- **Integrity-failed samples** are discarded. A trial's start and end must each come from a valid sample. The number of discarded samples is shown per trial.
- **No valid data yet** (sensors never published, or not RUNNING): A does not start a trial, and the screen says why.
- **Pressing B before A** in READY returns to the menu and records nothing.
- **Pressing Y with no trials** does nothing.
- **Leaving a task in RUNNING via stop** (OpMode ended): the in-progress trial is not recorded.
- **A spin that wraps the heading many times** must count every wrap. Missing a wrap is caught by the data-gap rule.
- **A robot bumped during the settle countdown:** the countdown restarts if the turn rate exceeds the stillness limit.
- **A trial still RUNNING after a very long time** keeps working; the counts don't overflow.
- **Signs wrong but measuring anyway** is allowed, with a warning on every result.

## Requirements *(mandatory)*

### Functional Requirements

- **FR-001**: The program MUST read sensor data only from the shared raw sensor facts (pod counts, OctoQuad IMU and OctoQuad localizer position) defined in spec 004. It MUST NOT read the OctoQuad or any sensor directly.
- **FR-002**: The program MUST NOT change the robot's configuration constants or the OctoQuad's stored settings. It only displays and logs values.
- **FR-003**: The menu MUST offer, in order: SIGNS, PUSH X (X and X2), PUSH Y, SPIN, FLIP, SUMMARY. Dpad up/down moves the selection and A opens it. Each row shows its trial count and current result.
- **FR-004**: Every screen MUST show a text drawing of the gamepad that labels only the buttons active on that screen.
- **FR-005**: Each task MUST follow the trial loop in User Story 1. In READY and RUNNING, A MUST only (re)capture the baseline and enter or stay in RUNNING. Only B ends a trial. A push trial is recorded by A on the distance screen (FR-007).
- **FR-006**: Button presses MUST be edge-detected: one physical press is one action.
- **FR-007**: Push distance MUST start every trial at a clean 72 in preset (3 field tiles, seam to seam), and A accepts it directly. The dpad adjusts by 1 in (up/down) and 1/16 in (right/left) only when the push missed the mark. The minimum is 48 in. (Changed 2026-12-19 at Darren's request; this replaces the "must dial each trial" rule.)
- **FR-008**: The program MUST compute each pod's counts per mm as the pod's count change divided by the taped distance in mm.
- **FR-009**: Push trials MUST be rejected, with the reason shown, when:
  - the heading changed more than 2° from the start at any point in the trial;
  - the perpendicular pod's travel exceeds 3% of the distance (for a Y push, the average of the X pods);
  - X and X2 differ by more than 1% (X push);
  - any value is more than 3% from the pod's theoretical value of 2000 counts per revolution over a 32 mm wheel (about 19.89 counts per mm);
  - a pod counted backwards;
  - the start or end sample is invalid.
- **FR-010**: The spin task MUST NOT start a trial until the IMU has been RUNNING and still for 10 s. Still means turn rate under 0.05 rad/s; the countdown restarts if it isn't.
- **FR-011**: For a spin, the program MUST:
  - track total heading change across every wrap;
  - set N to the nearest whole number of turns;
  - reject the trial if the reported turns are more than 0.1 turn from N, N is below 5, any consecutive valid samples jump more than a quarter turn, the scalar falls outside 0.9 to 1.1, the track width falls outside 100 to 250 mm, or the parallel pods did not move in opposite directions.
- **FR-012**: The heading scalar MUST be computed as the scalar the board was running with × 2π·N / reported total heading. The scalar the board was running with is the configured scalar that is applied at every start.
- **FR-013**: Track width MUST be computed as the difference between the two parallel pods' travel, in mm, divided by 2π·N. Pod travel uses this session's counts per mm when that result is ready, otherwise the configured constants, and the source used MUST be shown.
- **FR-014**: The program MUST compute the following for each measured constant: number of accepted trials, mean, sample standard deviation, and a 95% confidence interval half-width (Student's t).
- **FR-015**: A constant MUST be shown as ready to paste only when it has 3 or more accepted trials and its 95% half-width is within its target:
  - 1.0% for counts per mm;
  - 0.2% for the scalar;
  - 1.5 mm for track width;
  - 3.0 mm for each tracking-centre offset (a TCP error does not accumulate; 3 hand flips spread about 1 mm).

  The scalar also needs at least one clockwise and one counter-clockwise spin, and its value is the average of the two direction means. All targets and gate limits MUST be defined in one place.
- **FR-016**: Verdicts MUST be KEEP (current constant inside the 95% interval), CHANGE (outside; show the new value), or MORE TRIALS (not ready).
- **FR-017**: Y MUST remove only the last accepted trial of the current task. It does nothing when there are none.
- **FR-018**: The SIGNS task MUST latch each of the three gestures (User Story 4) when its magnitude threshold is met and report OK or reversed per pod and for the IMU. A re-zeroes between gestures.
- **FR-019**: The summary MUST list every constant per User Story 5. Every trial (accepted or rejected, with inputs and reasons) and the final summary MUST be written to a log file on the robot.
- **FR-021**: A FLIP trial MUST use the board's reported position (board frame) and heading at A and at B. Solve (R(θ1) − R(θ0))·e = Δposition for the reported point's error e in the board body frame. The new offsets are the current offsets − e.
- **FR-022**: A FLIP trial MUST be rejected when the rotation accumulated over the trial is more than 2° from ±180° (so 1.5 turns cannot pass) ("not a 180 flip: re-seat"), when |e| exceeds 100 mm ("check outline or offsets"), or when either sample is invalid ("invalid sample").
- **FR-023**: The FLIP procedure MUST tell the operator to turn on the floor without lifting the robot. Lifting stops the pods while the IMU still turns, which corrupts the result. It MUST also say to run SPIN first.
- **FR-024**: The summary MUST list TCP_OFFSET_MM_X and TCP_OFFSET_MM_Y (1 decimal) and show track/2 from SPIN next to TCP_OFFSET_MM_Y when SPIN has data.
- **FR-020**: Removing the old calibration programs MUST happen only after Darren reports a robot session with agreeing values.

### Key Entities

- **Task**: one menu entry (SIGNS, PUSH X, PUSH Y, SPIN, FLIP, SUMMARY), with its state and its trial list.
- **Trial**: one attempt. It has a baseline sample, an end sample, inputs (taped distance or turn count), computed values, and an outcome (accepted, or rejected with reasons).
- **Measured constant**: one of the five constants. It has its accepted values, statistics, current configured value, target uncertainty, and verdict.
- **Session**: all tasks and their trials since the program started. It is also the source of the summary and the log.

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001**: In scripted flow tests, any number of A presses in READY or RUNNING never changes the trial count. Every one of the 10 User Story 1 scenarios passes.
- **SC-002**: With synthetic data containing a known counts per mm, scalar, and track width, the program recovers each within 0.01% when the data is clean. Each gate in FR-009 and FR-011 rejects a trial built to violate it.
- **SC-003**: A full session (signs, 3 pushes per axis, 4 spins, summary) takes a trained operator 20 minutes or less.
- **SC-004**: On Darren's robot session, each newly measured constant either agrees with its current value within its 95% interval, or the difference is explained before any constant changes.
- **SC-005**: Every value marked ready to paste can be traced to its individual trials in the log.
- **SC-006**: After the old programs are removed, one calibration program remains. The build passes and the non-sim tests that passed before still pass.

## Assumptions

- **Producer first:** the producer feature (spec 005) is in place before implementation. It publishes the pod counts and OctoQuad IMU facts from every board read, applies the configured directions and scalar at every start, and clears the raw facts at start. If it is missing, this feature's first task stops and reports it, rather than adding a private sensor read.
- **Relative scalar formula:** the board's configured scalar is applied at every start and is the only source of the board's settings. That makes current × 2π·N / reported mathematically equal to the official procedure (scalar 1.0, then 2π·N / heading), without reconfiguring the board.
- **Precision basis:** 48 in is the minimum push, because 1/16 in tape resolution is 0.13% at that length. Longer pushes are encouraged; the official sample uses 8 ft.
- **Tracking-centre offsets are out of scope.** The official guide says to measure them with a tape and that they need not be exact.
- **The hub IMU is not used here.** It belongs to a later cross-check, if one is ever wanted.
- **Mounting:** the OctoQuad is mounted flat and the robot is on a level floor. The operator does not pitch or roll the robot during spins, per the official sample.
- **Pre-existing test failures:** 22 non-sim unit tests already fail, unrelated to odometry (recorded in spec 004's baseline). "Tests still pass" means no new failures.
