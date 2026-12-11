---
description: "Task list for the robot-debugging skill"
---

# Tasks: robot-debugging skill

**Input**: Design documents from `/specs/001-robot-debugging-skill/`

**Prerequisites**: plan.md, spec.md, research.md, data-model.md, contracts/, quickstart.md

**Tests**: This feature produces no runtime code. Validation tasks run the scenarios in `quickstart.md`, one per story.

**Rules for every task**:
- No git commit, push or branch.
- No Gradle edits.
- Never touch or cite `sim/`.
- See `contracts/invocation.md`.

## Format: `[ID] [P?] [Story] Description`

- **[P]**: can run in parallel (different file, no dependency on an unfinished task)
- **[Story]**: US1–US4 from spec.md

---

## Phase 1: Setup

- [X] T001 Load the `superpowers:writing-skills` skill, then create `.claude/skills/robot-debugging/SKILL.md`. Give it frontmatter `name: robot-debugging` and a trigger `description` covering "audit before deploy", "debug the robot / auto / teleop", and "robot run logs" (`contracts/invocation.md`). Add the command forms from `contracts/invocation.md`. Model the folder on `.claude/skills/speckit-plan/`.

---

## Phase 2: Foundational (blocks all stories)

- [X] T002 [P] Write `.claude/skills/robot-debugging/fault-checklist.md`, grouped by input kind. Each entry has the fields `data-model.md` Fault.id, Fault.applies_to and Fault.question. Cover:
  - **sensors:** single-dropout, persistent-missing, stale-value, spike-noise, wrong-id, latency, not-ready-at-init
  - **state:** single-sample-flip, static-carries-over-runs, auto-vs-teleop-defaults
  - **actuators:** servo-commanded-not-reached, motor-stall, sign-direction
  - **timing:** loop-jitter, action-never-ends, timeout-path-differs, thread-race, loop-stall (watchdog that logs `Thread.getAllStackTraces()`; robot code, so this is a finding, not part of this build)
  - **environment:** battery-sag, collision-pod-lift
  - **deployment and parity:** stale-build, hardware-map-name, test-vs-match-init
  - **evidence (from the 2026-12-10 baseline):** test-blind-spot (does the passing test measure this quantity at all?), comment-contradicts-value (a constant whose own comment records a different measurement)

  End the file with the line "merge `docs/robot/hardware-faults.md` entries here at run time".
- [X] T003 [P] Write the Haiku prompts in `.claude/skills/robot-debugging/agent-prompts.md`, following `contracts/agent-io.md`:
  - **Read-site searcher:** input is one input name plus the scope files. Output is a list of `data-model.md` ReadSite.input, ReadSite.file:line, ReadSite.excerpt (≤15 lines) and ReadSite.enclosing method. It must not judge behavior.
  - **Log filter:** input is the log path, the `KLog_<tag>` list and a time window. Output is matching lines, at most 200.
- [X] T004 Write the core sections of `.claude/skills/robot-debugging/SKILL.md` (depends on T001):
  - a roles table and the lite and full agent limits (`contracts/agent-io.md`);
  - "the main session never reads bulk files or logs";
  - the side effects that are not allowed (`contracts/invocation.md`);
  - the report skeleton, copied as a format reference from `contracts/report.md`;
  - links to `fault-checklist.md` and `agent-prompts.md`.

**Checkpoint**: the skill loads and shows its roles and checklist. No workflow yet.

---

## Phase 3: User Story 1 - Lite audit before robot time (P1) 🎯 MVP

**Goal**: `/robot-debugging audit <scope>` finds faults nobody listed, in changed code, and confirms them with red→green tests.

**Independent Test**: quickstart V1. The reverted single-frame tip vote is rediscovered.

- [X] T005 [US1] In `SKILL.md`, add audit step 1 (scope):
  - Default to `git diff HEAD~1 --name-only` plus `git status` files.
  - Extract `data-model.md` Scope.inputs and Scope.states.
  - Apply the Scope.files size rule: more than 15 means narrow the scope or suggest full.
  - Set `data-model.md` Scope.mode and Scope.level.
- [X] T006 [US1] In `SKILL.md`, add audit step 2 (search): send one Haiku read-site searcher per input, all in **one message**, using the T003 prompt.
- [X] T007 [US1] In `SKILL.md`, add audit step 3 (judge): Opus applies every applicable checklist Fault to each ReadSite and produces `data-model.md` CandidateFinding.fault_id, CandidateFinding.file:line, CandidateFinding.input_sequence, CandidateFinding.expected and CandidateFinding.actual. Apply the drop rule from `data-model.md` CandidateFinding (no input_sequence or file:line means dropped). Record every checked fault and read-site pair under "Checked, fine".
- [X] T008 [P] [US1] Add the Sonnet implementer prompt to `.claude/skills/robot-debugging/agent-prompts.md`. It gets one Opus plan (test spec and fix spec).
  - **For pure logic:** write a JUnit test in `TeamCode/src/test/java/...` next to the nearest existing test (for example `TagPoseFilterTest`, `TurretTest`). Run `./gradlew :TeamCode:testDebugUnitTest` and capture the red result. Apply the fix, then capture the green result.
  - **For hardware behavior:** add a `KLog.e("VIOLATION_<rule>", ...)` live check, or propose a SystemCheck step.
  - Return the diff summary plus the before and after output. Never go beyond the plan.
- [X] T009 [US1] In `SKILL.md`, add audit step 4 (implement and confirm): send one Sonnet with the T008 prompt per confirmed plan. Opus checks the red→green output and records `data-model.md` ConfirmedFinding.evidence and ConfirmedFinding.status, following the status changes in `data-model.md`.
- [ ] T010 [US1] Run quickstart V1:
  - Scratch-revert the vote in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics/actions/cameraVision/AprilTagDetectionAction.java` (`windowTipping`, line ~194) to single-frame logic.
  - Run `/robot-debugging audit` on that file.
  - Confirm a `single-dropout` finding with an input sequence.
  - Restore the file and delete the scratch test **after Darren OKs**.

**Checkpoint**: MVP done. The lite audit works on its own.

---

## Phase 4: User Story 2 - Lite debug of a reported symptom (P1)

**Goal**: `/robot-debugging debug "<symptom>"` never forms a hypothesis before showing the evidence gate.

**Independent Test**: quickstart V2 (robot offline) and V5 (parity). V3 runs when the robot is available.

- [X] T011 [US2] Add the Haiku gate-runner prompt to `.claude/skills/robot-debugging/agent-prompts.md` (after T008, same file). Every `adb` call gets a timeout. Commands:
  - `adb connect 192.168.43.1:5555`
  - `adb shell dumpsys package com.qualcomm.ftcrobotcontroller | grep lastUpdateTime`, compared with the newest mtime under `TeamCode/src/main`
  - `adb logcat -g`
  - `adb logcat -d -v time > $CLAUDE_JOB_DIR/tmp/run-<ts>.log`
  - grep for OpMode class names

  It returns `data-model.md` GateResult.adb, GateResult.build, GateResult.log_buffer, GateResult.opmode and GateResult.log.
- [X] T012 [US2] In `SKILL.md`, add the debug evidence gate (depends on T011):
  - Run the gate first and print it as the first report section.
  - `build: stale` means stop until Darren redeploys or confirms.
  - `log: none` means label every conclusion "from code only".
  - A buffer under 16 MB means tell Darren to run `adb logcat -G 16M`.
  - Mark R3 (the exact OpMode log line) as "verify against the first real log".
- [X] T013 [US2] In `SKILL.md`, add the debug workflow:
  - Set the scope from the symptom, then load `superpowers:systematic-debugging`, using the fault checklist to generate hypotheses.
  - Use Haiku log filters for `KLog_` tags such as `Loop_Speed`.
  - When the symptom names a test OpMode and a match OpMode, add a parity hypothesis: compare the `OpModeUtilities` and odometry executor setup, the `SharedData` defaults, auto-rezero and the loop load. Haiku reads both files.
  - End with a "Next robot run" section whenever any result is needs-robot.
  - Reuse audit steps 3–4 (T007, T009) for findings.
- [ ] T014 [US2] Run quickstart V2 with the robot offline (expect `adb: offline`, code-only labels, no hang). Run V5 on "odometry fine in CompareOdometryTest but off in TeleOp" (expect a parity row). Run V3 at the next robot session.

---

## Phase 5: User Story 3 - Full escalation (P2)

**Goal**: The lite pipeline plus 2–4 Opus agents that trace and verify independently.

**Independent Test**: In a forced full run on the odometry gap, the transcript shows that tracers didn't see each other's output and the verifier saw only the claim.

- [X] T015 [US3] Add the Opus tracer and verifier prompts to `.claude/skills/robot-debugging/agent-prompts.md` (after T011, same file).
  - **Tracer:** gets one input family, its ReadSites and the checklist. It returns CandidateFindings in the `data-model.md` CandidateFinding fields.
  - **Verifier:** gets only the claim (`fault_id`, `file:line`) and the code paths. It returns an input sequence plus expected and actual, or `cannot reproduce`, which drops the finding.
- [X] T016 [US3] In `SKILL.md`, add the escalation rules (spec FR-013) and the full workflow:
  - Announce the escalation and why.
  - Send the tracers in one message with no shared output.
  - Send the verifier per finding.
  - The main Opus merges into one plan for one Sonnet.
  - Keep the total at about 10 agents or fewer.
- [ ] T017 [US3] Run `/robot-debugging full debug "odometry 100-200 mm off in TeleOp after auto"` and check the independence conditions in the transcript.

---

## Phase 6: User Story 4 - Docs grow from findings (P3)

**Goal**: Each confirmed finding adds one dated line to `docs/robot/*.md`. The skill reads those files at the start of every run.

**Independent Test**: After one confirmed finding, the matching doc gains exactly one dated line naming the fault or rule and the `file:line`.

- [X] T018 [US4] In `SKILL.md`:
  - At the start of every run, read `docs/robot/hardware-faults.md` and `docs/robot/expected-behavior.md` if they exist and merge them into the checklist.
  - After each `data-model.md` ConfirmedFinding.status = fixed or needs-robot, append `data-model.md` ConfirmedFinding.doc_line in the form `- YYYY-MM-DD <fault or rule> — <file:line> — <evidence>`.
  - Create the file with a one-line header if it's missing.
- [ ] T019 [US4] Check T018 against the finding from T010 or T014. Ask Darren whether to keep the doc line (keep it if it came from a real bug, remove it if it came from the scratch revert in V1).

---

## Phase 7: Polish

- [X] T020 Re-read `SKILL.md` against `superpowers:writing-skills`: the trigger description is specific, the file is short enough to load cheaply, and there are no placeholders.
- [ ] T021 Run quickstart V4 (cost check: a lite run shows only Haiku, plus at most one Sonnet and no Opus subagents), then `./gradlew :TeamCode:testDebugUnitTest` (must be green).
- [ ] T022 Ask Darren before adding a pointer line to `CLAUDE.md`: "Debugging: use the robot-debugging skill (.claude/skills/robot-debugging)."

---

## Dependencies & execution order

- Setup (T001), then Foundational (T002, T003 in parallel; T004 after T001), then the stories.
- **US1** (T005–T010) is the MVP. US2 reuses US1's judge and confirm steps (T007, T009), so start US2 after US1.
- **US3** depends on US1 and US2, since the full mode wraps the same pipeline.
- **US4** depends on there being any confirmed finding (from US1 or US2).
- **Same-file order:**
  - `agent-prompts.md`: T003 → T008 → T011 → T015.
  - `SKILL.md`: T001 → T004 → T005 → T006 → T007 → T009 → T012 → T013 → T016 → T018 → T020.

## Parallel examples

- **Phase 2:** T002 (`fault-checklist.md`) and T003 (`agent-prompts.md`) together.
- **US1:** T008 (Sonnet prompt in `agent-prompts.md`) runs alongside T005–T007 (`SKILL.md`).
- **US2:** T011 (gate prompt) can be written while T009 is being finished, since they're in different files.

## Implementation strategy

1. **MVP:** Phases 1–3. Validate with V1 (the tip vote is rediscovered). That's already the proactive audit you wanted.
2. Add US2 for the evidence gate and debug, the biggest win for scarce robot time. Validate V2 and V5 offline.
3. Add US3 (full) only once a lite run has actually failed twice on a real problem.
4. US4 grows the docs with each run from then on.
