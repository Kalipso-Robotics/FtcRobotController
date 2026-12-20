# Data Model: Shared Raw Sensors

All four live in `localization/RawSensors.java` as `public static final` nested classes:
- all fields are `public final`;
- there is one all-args constructor;
- each has a `public static final EMPTY` constant;
- there are no setters.

Common fields, on every sample:

| Field | Type | Meaning |
|---|---|---|
| `seq` | `long` | Read number assigned by the producer, starting at 1. `0` = EMPTY. Board samples from one read share it. HubImu has its own. |
| `tNanos` | `long` | `System.nanoTime()` when the sensor was read. Same clock as `PoseHistory`. `0` in EMPTY. |
| `valid` | `boolean` | Validity rule per slot (below). `false` in EMPTY. |

## PodCounts

| Field | Type | Source (SDK) | Notes |
|---|---|---|---|
| `x` | `int` | `EncoderDataBlock.positions[CH_X=0]` | right parallel pod |
| `y` | `int` | `positions[CH_Y=1]` | perpendicular pod |
| `x2` | `int` | `positions[CH_X2=2]` | left parallel pod |

- **Valid when:** `EncoderDataBlock.crcOk`.
- **Already applied on the board:** encoder direction (`INVERT_*`).

## OctoImu

| Field | Type | Source | Notes |
|---|---|---|---|
| `headingRad` | `double` | `LocalizerDataBlock.heading_rad` | board frame, CCW +, already × `IMU_HEADING_SCALAR` on the board |
| `turnRateRadS` | `double` | `velHeading_radS` | board frame, CCW + |

- **Valid when:** `crcOk && localizerStatus == RUNNING` (i.e. `LocalizerDataBlock.isDataValid()`).

## OctoLocalizer

| Field | Type | Source | Notes |
|---|---|---|---|
| `status` | `OctoQuad.LocalizerStatus` | `localizerStatus` | `NOT_INITIALIZED` in EMPTY |
| `xMm`, `yMm` | `int` | `posX_mm`, `posY_mm` | board frame (y left), whole mm, TCP-offset point |
| `vxMmS`, `vyMmS` | `int` | `velX_mmS`, `velY_mmS` | board frame |

- **Valid when:** same as OctoImu.
- **No heading here:** heading has one home, OctoImu.

## HubImu

| Field | Type | Source | Notes |
|---|---|---|---|
| `yawRad` | `double` | `IMU.getRobotYawPitchRollAngles().getYaw(RADIANS)` | hub convention, CCW + |
| `yawRateRadS` | `double` | `IMU.getRobotAngularVelocity(RADIANS).zRotationRate` | hub convention |

- **Valid when:** the read returned without exception and both values are finite.

## Lifecycle (every slot)

Each slot holds EMPTY until its first publish. Each publish (seq ≥ 1) replaces the reference with a new sample, and `resetRawSensors()` returns it to EMPTY. A held sample never changes; only the slot's reference moves.
