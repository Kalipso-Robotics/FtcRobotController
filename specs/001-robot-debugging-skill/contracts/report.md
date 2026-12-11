# Contract: report format

```
## Gate                                  (debug only; always first)
adb: connected | build: STALE (apk 18:02 < src 18:40) | log buffer: 256K -> run `adb logcat -G 16M` | opmode: TwoTipSoloAuto | log: none (code-only)

## Scope
files: ... | inputs: ... | level: lite (escalated: no)

## Findings
| status | fault | file:line | input sequence | expected / actual | evidence |
|---|---|---|---|---|---|
| fixed | single-dropout | .../AprilTagDetectionAction.java:212 | [seen, missing] | stay tipped / flips to not-tipped | test TipVoteTest#oneMissingFrame red→green |
| needs-robot | pod-lift | .../OctoQuadOdo.java:88 | [impact] | pose holds / jumps 150 mm | live check VIOLATION_PoseJump added |
| dropped | stale-value | ... | none | — | verifier: cannot reproduce |

## Checked, fine
(fault × read site pairs checked and found fine, one line each, so the coverage is visible)

## Docs updated
docs/robot/hardware-faults.md +1 line

## Next robot run
(only if needs-robot > 0) the commands to capture logs and the OpMode to run
```
