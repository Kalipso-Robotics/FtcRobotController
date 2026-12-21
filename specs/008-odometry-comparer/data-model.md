# Data Model: Odometry Comparer

All of these are in-memory Java types nested in `OdometryComparer`, except the inputs, which are the existing `RawSensors` slots. Units: mm, rad, CW-positive heading, field frame for poses (same as `Position`).

## Inputs (existing, unchanged)

- `RawSensors.PodCounts` provides `seq`, `tNanos`, `valid`, `x` (right), `y` (perp), `x2` (left), as raw counts with board directions applied.
- `RawSensors.OctoImu` provides `headingRad` and `turnRateRadS`, in the board frame, CCW-positive, with the board scalar applied.
- `RawSensors.HubImu` provides `valid`, `yawRad` and `yawRateRadS`, in the hub convention (CCW-positive). It is `EMPTY` when the hub isn't read.
- The board pose in the robot frame comes from `OctoConfig.toRobotFrame`, already computed in `OctoQuadOdo.readBoard`.
- The match pose is `SharedData.getOdometryWheelIMUPosition()` after this tick's write.

## Track (one dead-reckoning estimator)

| Field | Rule |
|---|---|
| `x`, `y`, `theta` | Pose. Starts at the start pose. Only `reset` sets it. |
| `prevRightMM`, `prevLeftMM`, `prevBackMM` | Set by `seed` from the first valid sample after construction or reset. **No integration on the seeding sample** (research R4). |

`step(dRightMM, dLeftMM, dBackMM, dTheta)` follows research R3. The caller supplies `dTheta` and it is wrapped. Nothing is clamped and there is no fallback.

## Headings (three, each an accumulator)

| Field | Rule |
|---|---|
| `octo` | start θ + Σ wrap(Δ(sign·OctoImu.headingRad)) |
| `hub` | start θ + Σ wrap(Δ(−HubImu.yawRad)) / `HUB_IMU_HEADING_SCALAR` (1.032). Held (no delta applied) on a tick where `HubImu.valid` is false or the sample is `EMPTY`. |
| `pod` | start θ + Σ wrap(Δ((leftMM − rightMM)/TRACK_WIDTH_MM)) |

Each heading's previous raw value is seeded together with the tracks.

## Snapshot (immutable; replaced each tick; `volatile`)

| Field | Meaning |
|---|---|
| `seq`, `tNanos`, `boardValid`, `hubValid` | Copied from the inputs. |
| `headOcto`, `headHub`, `headPod` | The three headings, in rad. |
| `board` | BOARD pose: board localizer x/y in the robot frame, plus the octo heading. Never affected by match rezeroes. |
| `match` | MATCH pose: the live match pose. |
| `wheel`, `wheelHub`, `wheelOcto` | Track poses. |
| `spreadMM`, `spreadHeadRad` | Largest minus smallest across the four comparison poses' x/y distance and the three headings (FR-020). |
| `intervalMs`, `readMs` | From the tick (FR-012). |
| `fileOk` | False if the CSV couldn't be opened. |

BOARD caveat: the board localizer's own pose is in the board's frame, which starts where the board was last reset. BOARD is reported as the start pose plus the board's motion since seeding (same rotation offset trick as `OctoQuadOdo.updateAll`), so it is comparable with the others and ignores match rezeroes.

## Event

| Field | Rule |
|---|---|
| `kind` | One of `reset`, `match_reset`, `TRIAL`, `CHECK`. |
| `truth` | The declared pose for `reset`, `TRIAL` and `CHECK`. For `match_reset`, the newly written match pose. |
| errors | For `TRIAL` and `CHECK`: each pose's (x, y, θ) minus truth, and each heading minus truth θ (θ wrapped). |

## State transitions

```
NEW ──first valid board sample──► SEEDED ──valid sample──► integrate (row written)
  │                                  ▲
  └── invalid samples: row written with board_valid=0, no integration
reset(pose) from any state ─────────► NEW (pose set; next valid sample re-seeds)
close() ─► CLOSED (update/mark become no-ops)
```
