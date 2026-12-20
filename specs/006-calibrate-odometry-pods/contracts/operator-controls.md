# Contract: operator controls and procedure

This is the program's only interface: gamepad 1 in, telemetry and the log file out. The state machine behind it is in [data-model.md](../data-model.md), CalibrationFlow.

## Buttons

| Button | Meaning everywhere |
|---|---|
| Dpad up/down | Menu: move the selection. Distance entry: ±1 in. |
| Dpad right/left | Distance entry: ±1/16 in. |
| A | Open, zero/start, re-zero (while placing or moving), accept the distance, next trial. A never records a trial by itself. |
| B | Stop the trial, or go back. |
| Y | Undo the last accepted trial (result screen only). |

Every press is edge-triggered, so holding a button counts as one press.

## Procedure printed on each task's READY screen

- **SIGNS:** zero; push forward about 15 cm; A to re-zero; turn left about 90°; A; slide left about 15 cm; B.
- **PUSH X:**
  1. Mark the floor at the middle of the robot's front or back face.
  2. A to zero.
  3. Push straight forward along a wall, exactly 72 in (3 tile seams).
  4. B.
  5. A accepts the 72 in preset; use the dpad only if the push missed the seam.
- **PUSH Y:** the same, with the mark on the side face level with the Y pod, pushing straight left.
- **SPIN:**
  1. Robot square against a wall.
  2. Hands off until the settle countdown is done; any motion restarts it.
  3. A, then turn 5 or more full turns without lifting or tilting the robot, at about 1 turn/s or slower.
  4. Finish square against the same wall, then B.
  5. Do both directions.
- **FLIP** (after SPIN):
  1. Tape the robot's footprint outline on the floor, or use a field corner.
  2. Seat the robot in it and press A.
  3. Turn 180° ON THE FLOOR. Never lift it.
  4. Re-seat in the same outline, facing the other way, and press B.
  5. 3 or more flips, alternating CW and CCW.

## Telemetry content per state

- **MENU:** per task, its name, trial count, and short result. A warning appears if a sign is reversed.
- **RUNNING:** live pod travel (counts and approximate mm), heading in degrees, turns (spin), the heading deviation and cross-axis values for the gates, and the invalid-sample count.
- **ENTER_DISTANCE:** the distance in inches and mm, labelled "preset (3 tiles)" at 72 in or "adjusted" after a dpad press. A accepts either.
- **RESULT:** accepted or rejected, every reason, this trial's values, and the running mean, spread, half-width and verdict per constant.
- **SUMMARY:** one paste-ready line per constant (format in data-model.md), each with its verdict.

All screens end with the gamepad drawing, labelling only the buttons active on that screen.

## Log file

Written with `KFileWriter("CalibrateOdometryPods", …)` in RobotLogs as CSV:
- a header row;
- one row per evaluated trial: time, task, outcome, reasons, raw start and end counts, distance or turns, computed values;
- the summary lines at the end.
