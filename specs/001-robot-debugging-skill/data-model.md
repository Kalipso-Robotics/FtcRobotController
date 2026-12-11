# Data model: robot-debugging skill

These are the records the skill works with. They are markdown in agent replies and reports, not code types.

## Scope
- `mode`: `audit` | `debug`
- `level`: `lite` | `full`
- `target`: a diff, file paths, an OpMode class, or a symptom sentence
- `inputs[]`: things the code reads, for example Limelight result, OctoQuad pose, beam break, timer, `SharedData` getter, gamepad
- `states[]`: flags or state machines that decide behavior, for example tipped, `isDone`, the intake state
- **Rule:** in lite, the files must be the ones the diff or symptom touches. If there are more than about 15, suggest full.

## Fault (from `fault-checklist.md` plus `docs/robot/hardware-faults.md`)
- `id`: short slug, for example `single-dropout`
- `applies_to`: input kinds, for example `camera`, `encoder`, `digital`, `servo`, `timer`, `any-state`
- `question`: what to ask at each place the input is read, for example "What happens if exactly one frame is missing?"

## ReadSite (Haiku output)
- `input`, `file:line`, `excerpt` (at most about 15 lines), `enclosing method`

## CandidateFinding (Opus judgment)
- `fault_id`, `file:line`, `input_sequence` (for example `[seen, missing, seen]`), `expected`, `actual`
- **Rule:** missing `input_sequence` or `file:line` means the finding is dropped.

## ConfirmedFinding
- all CandidateFinding fields, plus:
- `evidence`: `test <TestClass#method> red→green` or `log <tag> <line>`
- `status`: `fixed` | `needs-robot` | `dropped`
- `doc_line`: the line added to `docs/robot/*.md`

**Status changes:** `candidate → dropped` (no sequence, or the verifier couldn't reproduce it) · `candidate → needs-robot` (hardware, check added) · `candidate → fixed` (test red→green) · `needs-robot → fixed` (log line seen).

## GateResult
- `adb`: `connected` | `offline`
- `build`: `current` | `stale` | `unknown`
- `log_buffer`: size, or `unknown`
- `opmode`: the class name that ran, or `unknown`
- `log`: path to the pulled log, or `none` (then all conclusions are "from code only")
