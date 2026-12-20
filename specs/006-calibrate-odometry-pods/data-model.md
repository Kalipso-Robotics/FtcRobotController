# Data Model: Calibrate Odometry Pods

All types are plain Java 8 classes in `kalipsorobotics/calibration/`, apart from the OpMode. Inputs are spec 004's `RawSensors.PodCounts` and `RawSensors.OctoImu`.

## CalibrationMath (static, pure)

**Limits**, all `public static final`, in one place (FR-015):

| Name | Value | Used by |
|---|---|---|
| `MIN_PUSH_IN` | 48.0 | distance entry |
| `MAX_PUSH_HEADING_DEG` | 2.0 | push gate |
| `MAX_CROSS_AXIS_FRAC` | 0.03 | push gate |
| `MAX_X_X2_PCT` | 1.0 | push gate |
| `MAX_SPEC_PCT` | 3.0 | push gate vs `SPEC_CPM` |
| `SPEC_CPM` | 2000 / (π·32) | sanity only |
| `MIN_TURNS` | 5 | spin gate |
| `MAX_TURN_FRAC` | 0.1 | spin gate |
| `MAX_STEP_RAD` | π/2 | spin data-gap gate |
| `SCALAR_MIN`, `SCALAR_MAX` | 0.9, 1.1 | spin gate |
| `TRACK_MIN_MM`, `TRACK_MAX_MM` | 100, 250 | spin gate |
| `SETTLE_S` | 10.0 | spin start |
| `STILL_RAD_S` | 0.05 | settle stillness |
| `TARGET_CPM_PCT` | 1.0 | readiness |
| `TARGET_SCALAR_PCT` | 0.2 | readiness |
| `TARGET_TRACK_MM` | 1.5 | readiness |
| `MIN_TRIALS` | 3 | readiness |

**Functions:**
- `Stats stats(double[] values)`: n, mean, sample std (0 when n < 2), 95% half-width (infinite when n < 2), per research R6.
- `PushResult evaluatePush(Axis axis, PodCounts start, PodCounts end, double distanceMm, double maxHeadingDevRad)`
- `SpinResult evaluateSpin(double totalHeadingRad, double maxStepRad, PodCounts start, PodCounts end, double cpmX, double cpmX2, double currentScalar)`
- `Verdict verdict(Stats s, double current, double target, boolean targetIsPercent)`

**Result types:**
- `PushResult`: `accepted`, `List<String> reasons`, `cpmX`, `cpmX2` (X push) or `cpmY` (Y push).
- `SpinResult`: `accepted`, `reasons`, `n` (turns), `ccw` (boolean), `scalar`, `trackMm`.
- `Verdict`: enum `KEEP`, `CHANGE`, `MORE_TRIALS`.

## HeadingTracker (stateful, pure)

`reset(double headingRad)` sets the baseline. `add(double headingRad)` accumulates the wrapped difference from the previous sample (`MathFunctions.angleWrapRad`).

It exposes:
- `total()`: signed radians, counting every wrap;
- `maxStep()`: the largest absolute wrapped step;
- `maxDeviation()`: the largest |unwrapped − baseline|.

## SignCheck (stateful, pure)

State: per gesture `FORWARD`, `TURN_LEFT`, `SLIDE_LEFT`, a latch of `UNSEEN`, `OK` or `REVERSED`, plus the constant names to blame.

- `rezero(PodCounts, OctoImu)` sets the baseline.
- `update(PodCounts, OctoImu)` latches per research R7. A latched gesture never changes until it is explicitly cleared.
- `anyReversed()` drives the menu warning (US4-4).

## CalibrationFlow (state machine plus session)

**States:** `MENU`, `READY`, `RUNNING`, `ENTER_DISTANCE`, `RESULT`, `SUMMARY`.
- The current task is one of `SIGNS`, `PUSH_X`, `PUSH_Y`, `SPIN`, `FLIP`.
- `SUMMARY` is a menu item with no trial loop.

**Inputs:**
- `onButton(Button b)`, with `Button` being `A`, `B`, `Y`, `UP`, `DOWN`, `LEFT`, `RIGHT`. The caller has already edge-detected them.
- `onSample(PodCounts p, OctoImu imu, OctoLocalizer loc, long nowNanos)`. All three must share one `seq`; repeated `seq` values are ignored and invalid samples are counted. A missing or invalid localizer only blocks FLIP.

**Session data:**
- Per task, the list of accepted trial values and the last result.
- For SPIN, separate CW and CCW lists.
- The `SignCheck`.
- Settle timer state: the time the IMU was first seen RUNNING and still.

**Transitions.** A press not listed for a state does nothing.

| State | Button | Effect |
|---|---|---|
| MENU | UP / DOWN | Move the selection (wraps). |
| MENU | A | Open the task: READY, or SUMMARY. |
| READY | A | If there's a valid sample (and, for SPIN, the settle is done; for FLIP, a valid board position): capture the baseline and go to RUNNING. Otherwise stay and set a "why not" message. |
| READY | B | Go to MENU. |
| RUNNING | A | Re-capture the baseline and reset the HeadingTracker. Stay in RUNNING. |
| RUNNING | B | Push task: go to ENTER_DISTANCE with the distance reset to `DEFAULT_DISTANCE_IN` (72). SPIN or FLIP: evaluate and go to RESULT. SIGNS: go to READY, keeping the latches. |
| ENTER_DISTANCE | dpad | Adjust the distance (±1 in, ±1/16 in, floor 0). |
| ENTER_DISTANCE | A | If distance ≥ `MIN_PUSH_IN`: evaluate, record if accepted, go to RESULT. Otherwise stay with a message. |
| ENTER_DISTANCE | B | Discard the trial and go to READY. |
| RESULT | A | Go to READY. |
| RESULT | Y | Remove the last accepted trial of this task, if any. |
| RESULT | B | Go to MENU. |
| SUMMARY | B | Go to MENU. |

The distance resets to the clean 72 in preset on every entry to ENTER_DISTANCE (FR-007).

**Outputs (read-only):**
- current state and task;
- the live values while RUNNING;
- the last result with its reasons;
- per-constant `Stats` and `Verdict`;
- summary lines;
- log rows (a queue drained by the OpMode).

## Measured constants

| Constant | Values come from | Current (OctoConfig) | Target |
|---|---|---|---|
| `COUNTS_PER_MM_X` | PUSH_X `cpmX` | `COUNTS_PER_MM_X` | 1.0% |
| `COUNTS_PER_MM_X2` | PUSH_X `cpmX2` | `COUNTS_PER_MM_X2` | 1.0% |
| `COUNTS_PER_MM_Y` | PUSH_Y `cpmY` | `COUNTS_PER_MM_Y` | 1.0% |
| `IMU_HEADING_SCALAR` | SPIN `scalar` (mean of CW mean and CCW mean) | `IMU_HEADING_SCALAR` | 0.2% |
| `TRACK_WIDTH_MM` | SPIN `trackMm` | `TRACK_WIDTH_MM` | 1.5 mm |
| `TCP_OFFSET_MM_X` | FLIP `tcpX` | `TCP_OFFSET_MM_X` | 3.0 mm |
| `TCP_OFFSET_MM_Y` | FLIP `tcpY` (note shows SPIN track/2) | `TCP_OFFSET_MM_Y` | 3.0 mm |

**Summary line format:** `NAME = valuef;   // [yyyy-MM-dd] CalibrateOdometryPods n=K ±H: v1/v2/v3` (the `f` makes it paste-ready into OctoConfig's float fields). Here H is the 95% half-width, shown as a percentage for counts per mm and the scalar, and in mm for track width.

## CalibrationScreen (pure renderer)

`List<String> render(CalibrationFlow f)` returns telemetry lines:
- a header;
- the state's content;
- a text drawing of the gamepad that labels only the buttons active in the current state (FR-004).

It has no hardware types.
