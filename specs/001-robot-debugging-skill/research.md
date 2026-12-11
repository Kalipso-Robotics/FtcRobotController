# Research: robot-debugging skill

## R1. How to tell if the deployed build is stale
- **Decision:** Compare `adb shell dumpsys package com.qualcomm.ftcrobotcontroller | grep lastUpdateTime` with the newest modification time under `TeamCode/src/main` (`find TeamCode/src/main -name '*.java' -newer <stamp>`, or `stat`). If source is newer than the install, report "stale build".
- **Rationale:** Darren often works with uncommitted edits on master, so the time of the last git commit is wrong. Reading the install time needs no robot code change.
- **Alternatives considered:** A `BUILD_ID` constant logged at init. It's more exact, but it needs a robot code change plus a Gradle step to stamp it, and Gradle edits must be flagged. A Gradle-stamped `BUILD_ID` was rejected; a hand-edited one can come later as a finding.

## R2. Log capture
- **Decision:**
  - The gate runs `adb logcat -g` to read the buffer size.
  - If it's under 16 MB, the gate tells Darren to run `adb logcat -G 16M` before the next run.
  - Logs are pulled with `adb logcat -d -v time > <job tmp>/run-<ts>.log`. Analysis filters by `KLog_` tag.
- **Rationale:** The 1.7 s capture happened because the buffer was too small. `KLog` already prefixes every tag with `KLog_`, and `Loop_Speed` is logged in both auto and TeleOp.
- **Alternatives considered:** Writing logs to a file on the robot. That needs robot code, and logcat already holds the data.

## R3. Finding which OpMode and init path ran
- **Decision:** A Haiku agent greps the pulled log for OpMode class names (the names found under `@TeleOp` and `@Autonomous`) and reports the first and last match. The parity check then compares that OpMode's setup calls (`OpModeUtilities` and module constructors, odometry executor, `SharedData` defaults) with the match OpMode's.
- **Rationale:** This catches "works in CompareOdometryTest, fails in TeleOp" without a robot run.
- **Open item:** The exact RobotCore log line that names the active OpMode needs checking against the first real pulled log. Until then, the grep matches class names.

## R4. Choosing a model for each agent
- **Decision:** Agent tool `model` field:
  - `haiku` for search, read and command agents;
  - `sonnet` for the single implementer;
  - `opus` for full-mode tracers and the verifier.

  The main session is Opus. Lite allows only one Sonnet. Haiku runs in parallel (several Agent calls in one message).
- **Rationale:** This is what Darren asked for. Haiku output stays short (excerpts and lists), which keeps the Opus context small.
- **Alternatives considered:** Sonnet as the lite orchestrator. Darren rejected it.

## R5. Using a verifier without anchoring it
- **Decision:** The full-mode verifier prompt contains only the claim ("input X with fault F at file:line misbehaves") and the code paths. It must output a concrete input sequence and the expected vs actual result, or say "cannot reproduce".
- **Rationale:** Findings come back confident whether or not they're right. An agent given the finder's reasoning tends to agree with it.

## R6. How a finding gets confirmed
- **Decision:** For pure logic (filters, voters, state machines, geometry), Sonnet writes a JUnit test in `TeamCode/src/test/...` next to the existing tests, using the triggering input sequence. It must fail before the fix and pass after. For hardware behavior, Sonnet adds a `KLog` live check (a `VIOLATION_<rule>` tag) or proposes a SystemCheck step. These stay "needs robot" until a log line confirms them.
- **Rationale:** A test written from the fault list doesn't depend on the author's assumptions, which answers the point that unit tests only test what you already imagined.

## R7. Skill format
- **Decision:** Project skill at `.claude/skills/robot-debugging/` with:
  - `SKILL.md` (frontmatter `name` and `description`, triggers, workflow);
  - `fault-checklist.md`;
  - `agent-prompts.md`.

  Write it using `superpowers:writing-skills`.
- **Rationale:** It follows the existing `.claude/skills/speckit-*` layout. Students get it through git.

## R8. Methods considered and rejected
- **TLA+:** the bugs come from sensors and timing, not distributed protocols. The cost is too high.
- **pstack:** there is no native Android equivalent for the FTC app. A loop-stall watchdog that logs `Thread.getAllStackTraces()` covers the need. It's robot code, so it goes on the checklist under timing, not into this build.
- **Laptop sim:** excluded by Darren.
