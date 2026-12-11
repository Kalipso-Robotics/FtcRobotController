# Feature Specification: robot-debugging skill

**Feature Branch**: none (work stays on `master`; Darren owns git)

**Created**: 2026-12-10

**Status**: Draft (design approved in brainstorming, 2026-12-10)

**Input**: User description: "Develop a strategy to debug bugs better that isn't limited to bugs I already know exist, and that considers real-world robot conditions (e.g. Limelight code that assumed 'not tipped' after missing the tag for one frame)."

## Background: why debugging went badly

From this project's own history (Dec 2026):

1. **The evidence was lost before debugging started.**
   - The robot ran a stale build: the logged shoot path had y=0, but the code says y=150.
   - The logcat capture kept only the last 1.7 s.
   - ADB dropped, so `docs/odometry-drift-analysis-2026-12-09.md` was written from code alone.
2. **Fixes went after symptoms.** When every MoveStraight timed out, the first moves were tuning timeouts and constants. The real cause was push-in logic that reversed on overshoot.
3. **The author and the reviewer had the same blind spot.** The Limelight tip check assumed every frame is valid, and its tests and review used the same assumption.
4. **Tests don't run what the match runs.** CompareOdometryTest does its own setup, so it says little about TeleOp, which has auto-rezero, other threads and a heavier loop.

Root causes: evidence is not captured, and nothing generates failure cases independently of the author's assumptions.

## Out of scope

- The laptop simulator in `TeamCode/src/test/.../sim/`. The skill never runs it and never trusts its results.
- The SystemCheck OpMode. It gets its own design later; this skill can emit SystemCheck steps as findings.
- TLA+ and other formal models.

## User Scenarios & Testing

### User Story 1 - Lite audit before robot time (Priority: P1)

Before deploying, Darren runs `robot-debugging audit <scope>` on changed files, a file or an OpMode. The skill lists the inputs and states the scoped code reads, finds every place each is read, and applies the fault checklist. It reports only findings that have a failing unit test or a log line behind them.

**Why this priority**: Most bugs are in fresh code (the Limelight bug was). This is the "find bugs I didn't know existed" path, and it costs no robot time.

**Independent Test**: Revert the Limelight tip voter to single-frame logic in a scratch copy, run the audit on that file, and confirm it reports the single-dropped-frame fault with a sequence like `[seen, missing]` and the `file:line`.

**Acceptance Scenarios**:

1. **Given** a diff that adds a sensor consumer, **When** the audit runs, **Then** every fault-checklist category that applies to that input is checked and named in the report as finding, fine, or not applicable.
2. **Given** a candidate finding with no input sequence that triggers it, **When** Opus judges, **Then** it is reported as dropped, not as a bug.
3. **Given** a confirmed pure-logic finding, **When** Sonnet implements it, **Then** a unit test fails before the fix and passes after, and `./gradlew :TeamCode:testDebugUnitTest` is green.

### User Story 2 - Lite debug of a reported symptom (Priority: P1)

Darren reports a symptom, for example "odometry is 100–200 mm off in TeleOp after auto, but CompareOdometryTest is fine." The skill first runs the evidence gate, then systematic-debugging within the scope of the symptom, using the fault checklist to generate hypotheses.

**Why this priority**: The stale build and the 1.7 s log wasted whole robot sessions. The evidence gate alone prevents that.

**Independent Test**: With the robot connected, run `debug` on a symptom and confirm the report begins with the four gate results: build current or stale, log buffer size, which OpMode ran, and whether a log was found.

**Acceptance Scenarios**:

1. **Given** the APK install time is older than the newest source change, **When** the gate runs, **Then** the skill says "stale build" and stops forming hypotheses until Darren redeploys or confirms.
2. **Given** no usable log, **When** debugging continues, **Then** every conclusion is labeled "from code only", and the report includes the capture commands for the next run.
3. **Given** a symptom that differs between a test OpMode and a match OpMode, **When** the scope is set, **Then** the parity check (different setup paths) is one of the hypotheses.

### User Story 3 - Full escalation (Priority: P2)

When lite isn't enough, the skill runs the same pipeline with several Opus agents: independent tracers for each input family and a fresh verifier.

**Why this priority**: It's rare and expensive, and is only needed for problems that cross subsystems.

**Independent Test**: Force full mode on the auto-vs-TeleOp odometry gap and confirm the tracers ran without seeing each other's results, and that the verifier saw only the claim and the code.

**Acceptance Scenarios**:

1. **Given** two lite passes ended without a root cause, **When** the skill continues, **Then** it says it's escalating to full and why.
2. **Given** a tracer's finding, **When** the verifier can't produce a triggering input sequence, **Then** the finding is dropped.

### User Story 4 - Docs grow from findings (Priority: P3)

Each confirmed finding appends one line to `docs/robot/hardware-faults.md` (a fault seen in the real world) or `docs/robot/expected-behavior.md` (a rule that must hold). The skill reads both files when they exist.

**Why this priority**: Darren doesn't have time to write the docs up front. This lets them grow on their own.

**Independent Test**: After one confirmed finding, the matching doc has one new dated line that names the fault or rule and the `file:line`.

### Edge Cases

- Robot not connected: the gate reports "no ADB" and the skill continues code-only, labeled as such. It must not hang on `adb`.
- Uncommitted edits: build freshness compares the newest source file's modification time, not the latest git commit.
- A finding in hardware behavior that can't be unit tested: it becomes a proposed live check or SystemCheck step, marked "needs robot". It doesn't count as confirmed until a log line shows it.
- Scope too broad in lite mode (for example "the whole codebase"): Opus narrows it to the files the symptom or diff touches, or suggests full mode.

## Requirements

### Functional Requirements

- **FR-001**: The skill MUST provide two modes: `audit <scope>` (proactive) and `debug <symptom>` (reactive).
- **FR-002**: The skill MUST provide two levels: lite (the default) and full (escalation only).
- **FR-003**: Lite roles MUST be:
  - one Opus (the main session) to plan, run the agents, review, advise and judge;
  - one Sonnet agent to write the code;
  - Haiku agents in parallel for searching, reading, pulling logs and simple commands.
- **FR-004**: Full MUST use the same roles plus 2–4 Opus agents: independent tracers, one per input family, and a fresh verifier that gets only the claim and the code.
- **FR-005**: Haiku agents MUST NOT judge behavior. They return excerpts, lists and command output.
- **FR-006**: `debug` MUST run the evidence gate before forming any hypothesis:
  - Is the deployed build current?
  - What is the logcat buffer size?
  - Which OpMode and init path ran?
  - Is a usable log present?
- **FR-007**: Every candidate finding MUST state a triggering input sequence and a `file:line`. Without both, it is dropped.
- **FR-008**: A finding is confirmed only by a unit test that fails before the fix and passes after, or by a log line from a real run.
- **FR-009**: The skill MUST ship a generic fault checklist. It MUST merge in `docs/robot/*.md` when present.
- **FR-010**: Confirmed findings MUST append one dated line to the matching `docs/robot/*.md` file, creating the file if needed.
- **FR-011**: The skill MUST NOT run or cite the laptop sim.
- **FR-012**: The skill MUST NOT commit, push or create branches.
- **FR-013**: Escalation from lite to full happens when any of these is true:
  - two lite passes ended without a root cause;
  - the symptom spans three or more subsystems;
  - an intermittent issue affects matches and the logs don't explain it.

### Key Entities

- **Scope**: the files, OpMode, or behavior under review, plus the list of inputs and states it reads.
- **Fault**: a checklist category (for example "single dropped frame") that applies to a kind of input.
- **Candidate finding**: input sequence, `file:line`, the fault it matches, and the expected vs actual behavior.
- **Confirmed finding**: a candidate finding plus its evidence (a failing-then-passing test, or a log line), its fix status, and the doc line it added.
- **Evidence gate result**: build freshness, log buffer size, the OpMode that ran, and whether a log was found.

## Success Criteria

- **SC-001**: A lite `debug` on "odometry 100–200 mm off in TeleOp after TwoTipSoloAuto, CompareOdometryTest fine" must:
  - report the `COUNTS_PER_MM_Y` comment-vs-value contradiction (`OctoConfig.java:105`);
  - report the CompareOdometryTest blind spot (return-to-start can't see a scale error);
  - show `build: unknown` when the robot is offline;
  - use far fewer Opus tokens than the no-skill baseline (about 112k).

  This is the primary check.
- **SC-001b**: A lite audit of the scratch single-frame Limelight voter reports the dropped-frame fault without being handed a diff. Secondary check: an audit given a diff already finds it.
- **SC-002**: A lite run uses at most one Opus context and one Sonnet agent. Haiku does all bulk reading.
- **SC-003**: No `debug` report forms a hypothesis before showing the evidence gate results.
- **SC-004**: Every reported confirmed finding has a test or a log line behind it. Zero findings are confirmed on reasoning alone.

## Assumptions

- Agents are launched with the Agent tool's `model` field set to `opus`, `sonnet` or `haiku`.
- The robot app ID is `com.qualcomm.ftcrobotcontroller`. Robot logs use `KLog_<tag>` tags.
- The Control Hub is reached at `192.168.43.1:5555` when connected.
