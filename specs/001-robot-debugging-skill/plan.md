# Implementation Plan: robot-debugging skill

**Branch**: none (stays on `master`, uncommitted; Darren owns git) | **Date**: 2026-12-10 | **Spec**: [spec.md](spec.md)

**Input**: Feature specification from `/specs/001-robot-debugging-skill/spec.md`

## Summary

A project Claude Code skill, `robot-debugging`, that finds bugs nobody has listed yet. It has two modes:
- `audit` checks code before it reaches the robot.
- `debug` handles a reported symptom.

It works by asking, at every place an input is read, what happens under each item in a generic robot fault checklist. Every finding must come with a triggering input sequence and be confirmed by a red→green unit test or a real log line.

It has two levels:
- **Lite (the default):** one Opus plans and judges, one Sonnet writes the code, and Haiku agents search and run commands in parallel.
- **Full (escalation only):** adds independent Opus tracers and a fresh Opus verifier.

`debug` always starts with an evidence gate (build freshness, logcat buffer, which OpMode ran, whether a log exists). The `docs/robot/*.md` files grow one line per confirmed finding. See [research.md](research.md).

## Technical Context

**Language/Version**: Markdown skill files (Claude Code skill format). The code it produces is Java (FTC SDK, Android) plus JUnit tests in `TeamCode/src/test`.

**Primary Dependencies**:
- the Claude Code Agent tool (`model`: opus, sonnet or haiku);
- `adb`;
- Gradle `:TeamCode:testDebugUnitTest` (run only, never edited);
- the existing `superpowers:systematic-debugging` skill (referenced, not copied).

**Storage**:
- `docs/robot/hardware-faults.md` and `docs/robot/expected-behavior.md`, created on the first confirmed finding;
- pulled logs in the job temp directory.

**Testing**: [quickstart.md](quickstart.md). V1 is the main check: the reverted single-frame tip vote must be rediscovered.

**Target Platform**: Claude Code on Darren's Mac, with the REV Control Hub over ADB at `192.168.43.1:5555`.

**Project Type**: Claude Code skill (process and docs). No new robot runtime code is part of this feature.

**Performance Goals**: Lite should use about 20% of full's tokens. Opus never reads bulk files or logs; Haiku returns excerpts of at most 15 lines and log matches of at most 200 lines.

**Constraints**:
- no laptop sim;
- no git commit, push or branch;
- no Gradle edits;
- the skill never starts an OpMode or powered motion;
- `adb` calls must time out (offline robot means "code-only", never a hang).

**Scale/Scope**: About 3 skill files. Lite scope is limited to the diff or symptom files; more than about 15 files means suggest full.

## Constitution Check

`.specify/memory/constitution.md` is the unfilled template, so there are no ratified principles. These gates come from the hard rules in `docs/biobuzz-robot-handoff.md` and the saved memory notes.

| Gate | Status |
|---|---|
| Copy an existing pattern; name it | PASS. The skill folder follows `.claude/skills/speckit-*`. Tests it produces follow the existing JUnit tests (for example `TurretTest`, `TagPoseFilterTest`). Live checks use `KLog`. |
| Reuse, never re-implement | PASS. It uses `KLog` tags, `MathFunctions` and the existing systematic-debugging skill. No new helpers. |
| No sim work | PASS. FR-011 forbids it. |
| Keep unit tests green | PASS. Every code-editing run ends with `testDebugUnitTest`. |
| Don't touch Gradle | PASS. R1 rejected the Gradle build stamp. |
| Darren owns git | PASS. FR-012. |
| Placeholders explicit | PASS. R3's open item is marked, to check against the first real log. |

Re-checked after Phase 1: still passing. The contracts add no runtime code and no new dependencies.

## Project Structure

### Documentation (this feature)

```text
specs/001-robot-debugging-skill/
├── spec.md
├── plan.md              # this file
├── research.md
├── data-model.md
├── quickstart.md
├── contracts/
│   ├── invocation.md    # commands, allowed side effects
│   ├── agent-io.md      # what each role gets and returns
│   └── report.md        # output format
└── tasks.md             # /speckit-tasks (not yet created)
```

### Source Code (repository root)

```text
.claude/skills/robot-debugging/
├── SKILL.md             # triggers, modes, levels, escalation, evidence gate, roles, workflow
├── fault-checklist.md   # generic robot faults by input kind (merged with docs/robot/*.md)
└── agent-prompts.md     # fixed Haiku, Sonnet, Opus tracer and verifier prompts (from contracts/agent-io.md)

docs/robot/              # created lazily by the first confirmed finding
├── hardware-faults.md
└── expected-behavior.md
```

**Structure Decision**: One project skill folder with three files. The fault checklist and prompts are separate so they can be edited without touching the workflow. That's the "adjust later when the docs exist" requirement. No robot code is added by this feature. Live checks and the loop-stall watchdog appear only as findings from skill runs.

## Complexity Tracking

No violations.
