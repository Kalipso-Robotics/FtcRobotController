---
name: robot-debugging
description: Use when FTC robot code misbehaves on the real robot (auto, TeleOp, odometry drift, vision, intake, shooter), when a test OpMode passes but the match fails, when robot logs or logcat need analysis, or before deploying changed robot code to scarce robot time.
---

# Robot debugging

## Overview
Bugs nobody has listed are found by asking every place an input is read: **"what happens when this input misbehaves the way real hardware does?"** The questions come from `fault-checklist.md`, not from the author's own assumptions. A finding counts only when a test fails before the fix and passes after, or when a real log line shows it.

**Never run or cite the laptop sim** (`TeamCode/src/test/.../sim/`). Never commit, push, branch, edit Gradle, or start an OpMode. Darren runs the robot.

## Commands
```
/robot-debugging audit [scope]        # before deploy. scope = files, OpMode, or default: uncommitted + last commit's files
/robot-debugging debug "<symptom>"    # something went wrong on the robot
/robot-debugging full audit|debug ... # force full level (normally reached only by escalation)
```

## Roles (both levels)

| Role | model | Does | Never |
|---|---|---|---|
| Main session | opus | plans, picks scope, applies the fault checklist, advises, judges, reviews diffs | reads whole files or logs itself (targeted reads within the budget below are fine) |
| Search / read / command | haiku, many in parallel (one message) | ReadSite lists, log filtering, gate commands | judges behavior |
| Implementer | sonnet, **one** | the red→green test, then the fix or live check | goes beyond the plan |
| Tracers + verifier | opus, 2–4 | **full only**: independent traces, fresh verification | see each other's output, or the finder's reasoning |

Prompts are in `agent-prompts.md`. Keep the whole run to about 10 agents or fewer.

**Agent types:**
- gate runner and log filter: `general-purpose` (they need Bash);
- read-site searchers: `Explore`;
- implementer: `general-purpose`.

**Lite budget for the main session (this is where the cost goes; every turn re-reads the whole context):**
- **Turn 1:** send the gate runner and every searcher together, in one message.
- **Turn 2 (optional):** one batch of follow-up reads, at most about 150 lines in total.
- **Turn 3:** judge and write the report.
- Need more than that? Say so and stop. Don't keep reading.

**Separation rule:** the session or agent that wrote the code never reviews it. Investigation is read-only and comes before any edit.

## Start of every run
Read `docs/robot/hardware-faults.md` and `docs/robot/expected-behavior.md` if they exist, and merge them into `fault-checklist.md`.

## Evidence gate (`debug`: always first, before any hypothesis)
First follow "Robot logs" in CLAUDE.md.

Send the Haiku **gate runner**. Print its result as the first report line:
`adb | build | log buffer | opmode | log`
- `build: stale` → stop. Ask Darren to redeploy or confirm before going further.
- `build: unknown` (robot offline) → say so. A local `.class` is not proof of what ran.
- `log: none` → label every conclusion **"from code only"**, and end with a "Next robot run" section.
- Buffer under 16 MB → tell Darren to run `adb logcat -G 16M` before the next run.
- Which OpMode ran is found by grepping class names. The exact RobotCore line still needs checking against the first real log.

## Workflow (lite = default)
1. **Scope.** List the files (diff, named OpMode, or the files the symptom touches), plus their **inputs** (camera, encoder/pose, beam break, servo, timer, `SharedData` getters, gamepad) and **states** (flags, state machines, `isDone`). More than about 15 files: narrow the scope or suggest full.
2. **Search.** One Haiku read-site searcher per input, all in **one message**, together with the gate runner. Give the gate runner the OpMode class names from the symptom. If the symptom just says "TeleOp", use the `@TeleOp` classes that the named auto hands off to (for example `TeleOpRed`/`TeleOpBlue`). Log filters on `KLog_<tag>` (for example `Loop_Speed`) run only when the gate returns a log.
3. **Judge.** For each ReadSite, apply every checklist fault that fits its input kind. A candidate finding = `fault_id`, `file:line`, **input sequence** (for example `[seen, missing, seen]`), expected vs actual. **No input sequence or no `file:line` means it is dropped.** Record every pair you checked under "Checked, fine".
   - For a config or scale fault, the input sequence is the physical action and what was read back, for example `strafe 1200 mm → reads 864 mm`.
   - `debug`: rank hypotheses by how many of the observed facts each one explains. Mark a hypothesis "contradicted" when a fact rules it out (for example "would corrupt heading, but heading is fine").
   - If the symptom names a test OpMode and a match OpMode, always add **parity** (setup path, `OpModeUtilities`, odometry executor, `SharedData` defaults, auto-rezero, loop load) and **test-blind-spot** (does the passing test even measure this quantity?).
4. **Implement.** One Sonnet per approved plan:
   - pure logic: red→green JUnit test next to the nearest existing test;
   - hardware: a `VIOLATION_<rule>` live check or a SystemCheck step, status `needs-robot`.

   The main session checks the red and green output, then reviews the diff.
5. **Record.** For each `fixed` or `needs-robot` finding, append to `docs/robot/hardware-faults.md` (a real-world fault) or `docs/robot/expected-behavior.md` (a rule that must hold). Create the file with a one-line header if missing. Format:
   `- YYYY-MM-DD <fault or rule> — <file:line> — <evidence>`
6. **Report** in this order: Gate · Scope · Findings table (status, fault, file:line, sequence, expected/actual, evidence) · Checked, fine · Docs updated · Next robot run.

If a protected file needs a change (`OctoConfig`, anything with dated measurements, or Darren's uncommitted edits), report it and ask. Don't edit it.

## Escalate to full when
- two lite passes ended without a root cause, **or**
- the symptom spans three or more subsystems, **or**
- an intermittent issue affects matches and the logs don't explain it.

Announce it and give the reason.

**Full workflow:**
- Step 3 becomes 2–4 Opus **tracers**, one per input family, sent in one message with no shared output.
- Then one Opus **verifier** per finding. It gets only the claim and the code, and must produce the input sequence or return `cannot reproduce`, which drops the finding.
- The main session merges the results into one plan for one Sonnet.

## Common mistakes
| Mistake | Fix |
|---|---|
| Tuning a timeout or constant because "it timed out" | Ask why the end condition never held. Timeouts are symptoms. |
| Reasoning about a run no one captured | Gate first. Label conclusions "from code only" and plan the capture. |
| "CompareOdometryTest passes, so odometry is fine" | test-blind-spot: return-to-start cancels scale errors. |
| Trusting a finding because it sounds certain | It needs an input sequence plus a red test or a log line. |
| The author reviewing their own change | Use a fresh agent, read-only, before any edit. |
