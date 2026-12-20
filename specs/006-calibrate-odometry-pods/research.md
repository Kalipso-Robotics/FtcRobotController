# Research: Calibrate Odometry Pods

Sources:
- OctoQuad Localizer Quickstart (DigitalChickenLabs, 2025-03-01, github.com/DigitalChickenLabs/OctoQuad/documentation);
- the official samples `HeadingScalarCalibrator.java` and `DeadwheelCalibrator.java` (code_examples/FTC);
- goBILDA 4-Bar Odometry Pod page (2000 counts per revolution, 32 mm wheel);
- the repo's current tools: `OctoGroundTruthCpm`, `OctoGroundTruthSpin`, `OctoStartup`, `OctoConfig.apply()`.

## R1. Counts per mm: empirical long push, distance taped after the push

- **Decision:** counts per mm = pod count change ÷ taped mark-to-mark distance. The distance is a clean 72 in preset (3 field tiles) that A accepts, adjustable by dpad if the push missed; 48 in minimum, and 3 or more trials are taken per axis.
- **Rationale:**
  - The Quickstart says *not* to use the theoretical value, and to measure empirically "over several meters". The official sample pushes 8 ft.
  - `OctoGroundTruthCpm` showed that a fixed, assumed distance produced 68% errors (2026-12-05), so the distance must be measured, never assumed.
  - 1/16 in resolution is 0.13% at 48 in and 0.09% at 72 in.
- **Alternatives considered:**
  - Fixed push length, as in the official sample and OctoTune: rejected for the failure above.
  - Theoretical value: rejected by the official guidance. It's kept only as a ±3% sanity gate.

## R2. Heading scalar: N turns against an edge, relative formula

- **Decision:** scalar = S0 × 2π·N / |reported total heading|. S0 is `OctoConfig.IMU_HEADING_SCALAR`, and N is the nearest whole number of turns.
- **Rationale:**
  - The official formula is 2π·N / heading measured with the board scalar at 1.0. The board multiplies the gyro output by its scalar linearly, so a heading reported at S0 equals S0 × the heading at 1.0. The two formulas are therefore identical.
  - `OctoConfig.apply()` runs at every init and is "the only source of the values on the board" (its own Javadoc), so S0 is known exactly.
  - This avoids reconfiguring the board, which would break spec 004's single-writer rule.
  - With S0 already close, the reported turns land within a fraction of a percent of N. Rounding to find N is therefore unambiguous; at a 10% scalar error, 10 turns would be a full turn off.
- **Alternatives considered:** set the board to 1.0 as the official sample does. That needs this program to configure the board and recalibrate the IMU, which is a second writer. Rejected; R2's math gives the same answer.
- **Kept from the official sample:**
  - wait for RUNNING;
  - settle still for 10 s;
  - turn against a solid edge;
  - don't pitch or roll;
  - sanity band 0.9 to 1.1.

## R3. Turn count from rounding, not dialed

- **Decision:** N = round(|total| / 2π). Reject if |total/2π − N| > 0.1 turn or N < 5.
- **Rationale:**
  - It needs no input, and the 0.1-turn gate (36°) catches "not back square to the wall" far beyond what the scalar residual could explain.
  - The official sample uses 5 turns. More turns are better, because the end-alignment error is divided by N.
- **Alternatives considered:** dialing N with the dpad. That adds a step and a way to get it wrong. Rejected.

## R4. Track width from the same spin

- **Decision:** track = (mmX − mmX2) / (2π·N·dir), where dir = +1 for CCW and −1 for CW.
  - The board frame has +Y to the left and CCW positive.
  - The right pod X (port 0) is at y = −track/2 and reads +track/2 · θ.
  - The left pod X2 (port 2) is at y = +track/2 and reads −track/2 · θ.
  - So mmX − mmX2 = track · θ.
- **Gate:** the pods must move in opposite directions, with X moving the same way as the spin. Wrong signs mean swapped ports.
- **Rationale:**
  - It is independent of the pivot point: the difference between two parallel pods cancels where you spun. This is the existing GroundTruthSpin derivation.
  - The angle comes from the turn count, not the IMU, so track width doesn't inherit IMU scale error.
- **mm source:** this session's counts per mm if ready (R6), otherwise OctoConfig's. The screen shows which.

## R5. Data integrity and gates

- **Decision:**
  - Consume samples by `seq`, skipping repeats.
  - Use only `valid` samples, and count invalid ones.
  - A trial's baseline and end must be valid samples.
  - Spins are rejected if two consecutive valid samples' wrapped heading step exceeds π/2. That's a missed wrap or a data gap, never unwrapped across.
  - Pushes are rejected if the heading ever deviates more than 2° from the baseline, if cross-axis travel is over 3%, or if X and X2 disagree by more than 1%.
- **Rationale:**
  - The Quickstart says to discard samples that fail CRC.
  - Hand spins run at about 1 turn/s, which is roughly 0.13 rad per 20 ms loop, far under π/2.
  - The push limits come from the existing tools (`WARN_X_X2_PCT = 1.0`) and from what a straight push along a wall achieves.
- **Stillness for the settle:** turn rate under 0.05 rad/s (about 3°/s). Any higher restarts the 10 s countdown.

## R6. Statistics and readiness

- **Decision:**
  - Report n, mean, sample standard deviation, and the 95% half-width t(0.975, n−1) · s / √n, using a t table for df 1 to 30 and 2.042 beyond that (conservative).
  - A constant is ready when n ≥ 3 and the half-width is within target: 1.0% for counts per mm, 0.2% for the scalar, 1.5 mm for track width.
  - Verdict: KEEP if |current − mean| ≤ half-width, otherwise CHANGE. Not ready gives MORE TRIALS.
- **Rationale:**
  - This is the standard small-sample confidence interval. The spread across trials is the honest error bar, which is how the existing tools already work.
  - The targets come from the error budget. A 1% counts-per-mm error is 20 mm over 2 m, within the 50 mm goal with margin for heading.
  - For reference, the 2026-12-10 X trials (20.178 / 20.026 / 19.834) give a ±2.1% half-width. The tool would honestly ask for more trials there.
- **Scalar specifics:**
  - The value is the mean of the CW mean and the CCW mean, which cancels one-sided bias.
  - The half-width comes from all spins pooled, which is conservative because it includes the direction difference.
  - At least 1 CW and 1 CCW spin are required.
- **Alternatives considered:** automatic outlier rejection. With n of 3 to 6 it isn't meaningful, and the operator has Y (undo) after seeing a suspicious trial. Rejected.

## R7. Signs check: read-only latches

- **Decision:** three gestures, each latched once its magnitude is met. Distances use the theoretical counts per mm.

  | Gesture | Trigger | Pass condition |
  |---|---|---|
  | Forward | mean X pod travel ≥ 100 mm, \|heading\| < 10° | both X and X2 positive |
  | Turn left | \|heading\| ≥ 45° | heading positive |
  | Slide left | \|Y\| ≥ 100 mm, \|heading\| < 10°, mean \|X\| < 50 mm | Y positive |

  It reports OK or reversed, naming `INVERT_X`, `INVERT_X2`, `INVERT_Y`, or the IMU or board frame. It never changes the board.
- **Rationale:** these are the checks from OctoStartup and the Quickstart's direction rule ("pushing in +X increases the X count"), without OctoStartup's board writes, so a single writer is kept.

## R8. Structure: pure logic plus a thin OpMode

- **Decision:** five small pure classes, each tested by JUnit, plus one OpMode that only connects SharedData, the buttons, telemetry, and the log file.
- **Rationale:**
  - Every precision rule and every button rule is testable at the desk, so nothing depends on scarce robot time.
  - This follows the team's existing pattern of pure logic with thin hardware wrappers.
- **Reuse:**
  - SDK `gamepad.xWasPressed()` for edge detection (FR-006);
  - `MathFunctions.angleWrapRad` for wrapping;
  - `KFileWriter` for the log;
  - `SharedData.getPodCounts()` / `getOctoImu()` from spec 004.

## R9. Dependency on the producer (spec 005)

- **Decision:** the first task checks that the raw slots are actually published, i.e. that a non-test caller of `SharedData.setPodCounts` exists, and records the call that starts the producer. If none exists, implementation stops and reports.
- **Rationale:** without that gate, an implementer would add a private OctoQuad read, which undoes spec 004.
