# Shooter RPS Iterative Learning Controller (ILC + slow gain tuner)

> **Superseded 2026-12-22** by `specs/010-flywheel-tuner/`. The code this describes was removed; use FlywheelTuner and ShooterLog.

Date: 2026-11-30. Status: implemented, not yet run on the robot.

## Why
Steady-state flywheel error is already near the hub's 0.71 RPS velocity step (kF re-measured 2026-11-27, voltage
comp on). What PIDF can't remove is the **ball dip**: feedback only reacts after the ball has slowed the wheel.
`PushBall` feeds on fixed timers, so every volley is a repeated trial, which is the setting ILC is built for: learn a
power profile that boosts the wheel just *before* the balls arrive.

Portfolio story: error per phase, open loop → PID → PIDF → PIDF+ILC → PIDF+ILC+tuned gains, with real data.

## Constraints
- Learning is offline (Python on CSVs from the SD card). The robot only logs and plays back.
- `TeleOp.java` is not touched.
- `ShooterConfig.ILC_PLAYBACK` / `ILC_LOG` are Dashboard booleans. Both default to off, which means the robot behaves
  exactly as before: the extra power is `+ 0.0` and no file is opened.
- ~0.1 ms loop cost: one array lookup, plus one buffered CSV line when logging.
- No overfitting to ball size, order or count: the profile is learned from the median volley, and a held-out gate
  checks every (count, size) tag class.

## Session loop (one practice session = one ILC iteration)
1. **Record.** `ShooterILCTrainer`, or TeleOp with `ILC_LOG`, writes `RobotLogs/ShooterILC_<date>.csv` with columns
   `t_ms, mode, target, rps, rawPower, power, voltage, msSinceFeed, volleyId, tagCount, tagSize`.
2. **Pull.** `adb pull /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs/ ~/OdometryLog/`
3. **Learn.** `python3 shooter_ilc.py learn <csvs> --profile current.csv --out session_N/next.csv --prev-report session_N-1/learn_report.json --kf <kf> --kp <kp>`
4. **Push.** `adb push next.csv .../OdometryLog/ilc_profile.csv` (no rebuild). Copy `kf_out` / `kp_out` into
   ShooterConfig; `next.csv` assumes `kf_out`.
5. **Report.** `python3 shooter_ilc_report.py <all csvs> --reports session_*/learn_report.json --out figs`

## Robot side
- **`modules/shooter/ShooterILC`**
  - Loads `OdometryLog/ilc_profile.csv` (`bin,u`, 20 ms bins). A missing or bad file gives zeros.
  - `correction(target, kF) = clamp(u[bin]·kF·target, ±ILC_MAX_POWER)`. It is 0 when playback is off, when there is no
    feed mark, or when the time is outside the window.
  - The recorder opens its file lazily, skips duplicate `t_ms` rows, and flushes once per volley window.
  - Static tags (`setMode`, `setTag`) are set only by the Trainer. `volleyId` counts `markFeed` calls.
- **`KMotor.goToRPS(target, extraPower)`**
  - `extraPower` is added to the PIDF output (clamped to [0, 1]) *before* voltage scaling and the final clamp.
  - It exposes `getLastRawPower` / `getLastPower`.
- **`Shooter`**
  - Owns a `ShooterILC`.
  - `goToRPS` passes `ilc.correction(t, controller kF)` and records the loop.
  - The bang-bang path uses `setPower`, so it gets no ILC, by design.
- **`PushBall`** calls `ShooterILC.markFeed()` once, **when `preFeed` finishes, i.e. when the stopper is commanded open**.
- **`ShooterConfig`:** `ILC_PLAYBACK = false`, `ILC_LOG = false`, `ILC_MAX_POWER = 0.15`.
- **`test/shooter/ShooterILCTrainer`**
  - `MODE` is one of OPEN_LOOP, PID, PIDF, PIDF_ILC, PIDF_ILC_TUNED.
  - Gain overrides: `PID_KP` / `PID_KI`, `TUNED_KF` / `TUNED_KP`.
  - Controls on GP1: Y toggles the flywheel, RB/LB pick near/mid/far RPS, the dpad sets 1/2/3 balls, X sets big/small,
    and A fires one real PushBall volley.
  - A volley only fires after `SPINUP_MS` at the target, so every phase fires the same way.

## Offline side (`pythonScripts/shooter_ilc.py`)
1. **Volleys.** Rows 0–1.6 s after `markFeed`, on 20 ms bins of `e = (target − rps)/target`. A loop gap over 60 ms
   drops the volley.
2. **Model.** `τ·ω̇ = K·p(t − d) − ω` is fit by least squares on the loop rows between volleys (p = rawPower, which is
   already voltage-normalized). The delay `d` is in loops, from cross-correlation. A volley's disturbance is the
   model's residual, summed per bin. All simulation runs at the logged loop rate.
3. **ILC (norm-optimal).**
   - `Δu = −(GᵀG + ρI)⁻¹Gᵀē`, where G is the lifted closed loop (PIDF + plant) over the 80 bins and ρ = 0.1 × G's
     mean gain.
   - `u⁺ = Q(clamp(u + γΔu))`, with γ = 0.5 and Q a 3-bin moving average.
   - Error bins under half a hub step count as 0.
   - u is clamped where the robot clamps it.
4. **kF bleed.** `kF_need = 1/K` from the model fit on the between-volley holds. kF moves toward it by at most ±5%,
   and the steady offset u learned (its recovered tail) is removed, so u ends at 0.
5. **Gain tuner** (only when the ILC update RMS is below 0.01).
   - Simulate kP from 0.5× to 2× with u, the 0.71 RPS quantization and every volley's disturbance.
   - Cost `J = Σe² + 10·overshoot²`.
   - Step at most 25% toward the best kP, and only if J drops by 3% or more.
6. **Do-no-harm gate.**
   - Learn on even volleys, then replay the odd volleys' disturbances with the old and the new profile.
   - Accept if the median IAE drops and no tag class gets more than 2% worse. Otherwise halve γ and try once more;
     otherwise keep the old profile.
   - Revert to the previous session's input profile and gains if this session's measured IAE is more than 10% worse.
7. **Output.** `next.csv`, plus `learn_report.json` with γ, d, the model, kF/kP in and out, per-tag held-out IAE,
   the profiles in and out, the session IAE and the predicted IAE.

`selftest` runs a simulated robot:
- first-order plant (τ 0.30 s) with a kF that is 3% off;
- power that takes effect one loop late, a 10–14 ms loop and 0.71 RPS encoder steps;
- big/small balls in random order and count.

It runs 6 sessions and scores each profile on one fixed benchmark ball sequence. Result: IAE 0.756 → 0.613 after one
iteration (−19%), stable at about 0.62 after that, with kF converging to 0.0163 (the true value).

`shooter_ilc_report.py` produces:
- `phase_dip.png`
- `phase_metrics.png` / `phase_metrics.csv`: dip depth, recovery (±0.75 RPS held 150 ms), IAE, overshoot, steady
  RMS and spin-up time
- `iae_vs_iteration.png`
- `u_profiles.png`
- `heldout_per_tag.png`
- `model_vs_measured.png`

## Changes from the original plan (and why)
| Plan | Built | Why |
|---|---|---|
| `markFeed` when `stopperOpen` (the 100 ms wait) finishes | when `preFeed` finishes (stopper commanded open) | balls can reach the wheel during that wait, which leaves the profile no lead time to boost ahead of the dip |
| `SystemClock.uptimeMillis()` | `System.currentTimeMillis()` | `SystemClock` returns 0 in laptop tests (`returnDefaultValues`), and the sim's ClockRewriter virtualizes `currentTimeMillis` |
| P-type `u + γ·ē[k+d]` | norm-optimal step with the fitted lifted model | the wheel's τ (≈0.3 s) is about 4× the dip width, so the P-type step moved u by only ~0.02 per session and the selftest gate never accepted it |
| 20 ms-bin model | loop-rate model and simulation | at 20 ms the extra delay made high kP look unstable, and the tuner drifted kP down to 0.113 when the true optimum is 0.14–0.2 |
| kF from the steady-hold `rawPower/rps` bias | `1/K` from the same rows' model fit | the ratio of 0.71-step RPS readings swung ±5% between sessions; 1/K stayed within 0.6% |
| gate: every tag class must improve | median improves, and no class gets more than 2% worse | a class often holds only 1–2 held-out volleys, so "strictly better" failed on 0.001 noise |
| revert if J got worse | revert if more than 10% worse | the session-to-session IAE noise is about 10% |
| `volleyId` set by the Trainer | `volleyId` counts `markFeed` | TeleOp logs then segment the same way, with no extra setter |

## Verification
- `ShooterILCTest`: 6 tests covering flags off, the mid-window bin, the window edges / no mark, the clamp,
  missing/bad profiles, and duplicate `t_ms`.
- The full suite failure count stays at the existing 32 failures on origin/master.
- `python3 shooter_ilc.py selftest` passes. `learn` runs on the synthetic CSVs, and the report writes 6 PNGs.
- **On the robot:**
  1. Run the Trainer in PIDF mode with `ILC_PLAYBACK` off and compare it with a PIDFDataGraph run. The RPS should
     match, which confirms the off path has no effect.
  2. Run the 5-phase protocol: battery ≥ 12.5 V; alternating blocks P0–P4; near/mid/far × ~10 volleys per phase;
     ball count, size and order from a randomized sheet.

## Known limits
- The profile is one shape for all targets, scaled by kF·target. If near and far shots dip differently, the gate's
  per-tag check will show it, and the fix is a per-target profile.
- The learned boost saturates at `ILC_MAX_POWER` (0.15) in the sim. Raise it only after real logs show the
  saturation.
- The kP tuner trusts a first-order model. Its 25% step and its 3% margin keep a wrong model from doing much harm.
