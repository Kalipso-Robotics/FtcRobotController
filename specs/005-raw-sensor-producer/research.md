# Research: Raw Sensor Producer

## R1: Where the board-to-sample mapping lives

- **Decision**: Static factories on the spec 004 sample classes:
  - `PodCounts.from(EncoderDataBlock, seq, tNanos)`
  - `OctoImu.from(LocalizerDataBlock, seq, tNanos)`
  - `OctoLocalizer.from(LocalizerDataBlock, seq, tNanos)`
  - `HubImu.of(seq, tNanos, yawRad, yawRateRadS)`, which sets `valid` from finiteness
- **Rationale**: The validity rules and port mapping are the raw-layer contract (spec 004 FR-005). Keeping them next to the class Javadoc that states them means one file to read. The SDK block classes are public static with public fields, and `RawSensors` already compiles against `OctoQuad` in desk tests, so the factories are testable without hardware (FR-007).
- **Alternatives**:
  - A separate mapper class: one more file for four methods.
  - Private methods in `OctoQuadOdo`: not reachable from a test without loading Android-backed code paths.

## R2: Validity (from the SDK 11.0.0 sources)

- `EncoderDataBlock.isDataValid()` returns `crcOk`. `PodCounts.valid` uses it.
- `LocalizerDataBlock.isDataValid()` returns `crcOk && localizerStatus == RUNNING`. Both `OctoImu.valid` and `OctoLocalizer.valid` use it.
- A null `localizerStatus` (block never filled) maps to `NOT_INITIALIZED`, so a sample never holds null.
- The pose path keeps using the localizer block's validity only (FR-006).

## R3: Ports

`OctoConfig.CH_X = 0`, `CH_Y = 1`, `CH_X2 = 2`. The factory indexes `positions[]` by these constants, never by literals (FR-003).

## R4: seq and timing

- `seq` is a counter field in `OctoQuadOdo`, incremented once per published board read. It is never reset on instance reuse (spec assumption: seq continues across auto→TeleOp).
- `tNanos` is the existing `sampleNanos`, taken just before the read. It is already the pose's timestamp (`setOdometryWheelIMUPosition(pos, sampleNanos)`), so raw and estimate share a clock.
- The hub sample has its own counter and its own `System.nanoTime()` taken just before the hub read.
- The constructor's read (right after IMU calibration) goes through `readBoard()`, which does not publish. Publishing happens only in `updateAll()`, which already returns early before Start (FR-009).

## R5: Publish order and atomicity

All three board samples are built first. Then three volatile sets run, and these cannot throw. A consumer gets same-read data by re-reading until the seqs match (spec 004 contract), so set order doesn't matter. Building before setting is what gives "all three or none" if anything throws mid-tick.

## R6: Hub gyro

- **Decision**:
  - `OdometryConfig.PUBLISH_HUB_IMU` (a Dashboard-tunable `public static boolean`, default `false`), read every tick so Dashboard can flip it live.
  - `OctoQuadOdo` keeps a reference to the `IMUModule`, handed in by `startOdometry` on both the fresh and reuse paths.
  - It calls `getIMU()` each time, because `IMUModule.getInstance` re-fetches the device on reuse.
  - Values: `getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS)` and `getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate`.
  - Any exception, or a non-finite value, publishes an invalid sample and logs it.
- **Rationale**: Spec 006 doesn't need it, and it adds I2C traffic on a device the main thread also reads (`FieldOrientedDrive`). The SDK serializes access per device, so it's safe, but it isn't free.
- **Alternative**: Always on. Rejected until it's measured.

## R7: Read cost

- **Decision**: Measure with the existing `Tick.readMs` and `Tick.intervalMs`, logged by `OctoQuadSharedDataTest`. Darren records a baseline on the pre-change build, then repeats on the new build. The pass threshold is a median `readMs` increase of 2 ms or less (SC-003). No feature switch for the combined read.
- **Rationale**: Spec 004 said "measure first". The extra encoder block is 8 int32 positions, 8 int16 velocities and a CRC, about 50 bytes. That is roughly 1 ms at 400 kHz, so it's expected to pass. A switch would add a second code path to keep alive.

## R8: Retirements (corrected against the code)

- `OctoQuadOdo:212` `setRawIMU(prevBoardThetaRad)`: removed. Wheel `Odometry` and `OdometryLogger` still use `PositionHistory.rawIMU`, so that class doesn't change.
- `Tick.boardX/boardY/boardThetaRad`: removed. The only reader is `OctoQuadSharedDataTest`. Its CSV columns become `boardRawX_mm, boardRawY_mm, boardRawHeading_deg`, from `OctoLocalizer`/`OctoImu`, and it adds `rawSeq` and `podSeq` for SC-004, re-reading (up to 3 times) until the two match, per the spec 004 consumer rule. They are labelled raw so the frame change is visible.
- `unhealthyCounter`: kept (FR-013).
