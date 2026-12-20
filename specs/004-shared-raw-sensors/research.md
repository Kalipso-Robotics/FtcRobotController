# Research: Shared Raw Sensors

All decisions below were resolved from the repo and the SDK 11.0.0 source; no open questions remain.

## R1. How to publish without torn reads

- **Decision:** Each sample is a `final` class with only `final` fields, built once by its constructor. SharedData holds one `private static volatile` reference per slot. A setter swaps the reference, and a getter returns it as-is, with no copy.
- **Rationale:**
  - Java's memory model guarantees that a reader sees every `final` field of an object it obtained through a `volatile` read, so no lock is needed.
  - It's the same pattern as `OctoQuadOdo.Tick` (`private volatile Tick lastTick`), which already works on the odometry thread.
  - Returning the instance needs no copy because nobody can change it.
- **Alternatives considered:**
  - Mutable object + `synchronized` (like `clearLimelightFix`): readers must copy and every access takes a lock.
  - Mutable `Position` overwritten in place, as the pose slot does today: torn reads are possible. That's the thing this feature exists to avoid.
  - `AtomicReference`: same guarantee as `volatile`, more ceremony.

## R2. One file or four

- **Decision:** One new file, `localization/RawSensors.java`, holding four nested `public static final` classes (`PodCounts`, `OctoImu`, `OctoLocalizer`, `HubImu`), each with an `EMPTY` constant.
- **Rationale:** About 100 lines, and the whole raw contract can be read on one screen. Consumers write `RawSensors.PodCounts`, which also says which layer the type belongs to.
- **Alternatives considered:**
  - A `localization/raw/` package with four files: more files, and the contract gets split up.
  - Nesting the classes inside SharedData: SharedData is already 506 lines with unrelated slots.

## R3. Field types and units

- **Decision:**
  - Pod counts are `int`, matching `EncoderDataBlock.positions`.
  - Board heading and turn rate are `double` radians and rad/s, widened from the SDK's `float` (no loss).
  - Board x and y are `int` mm and vx/vy are `int` mm/s, widened from the SDK's `short`.
  - Localizer status is the SDK enum `OctoQuad.LocalizerStatus`.
  - Hub yaw and yaw rate are `double` radians and rad/s.
- **Rationale:** Raw means as reported, so no unit change. Widening only avoids overflow surprises when consumers do arithmetic.
- **Alternatives considered:** Storing status as its integer code. Rejected: the enum is what `isDataValid()` compares against, and unit tests already load SDK types (`OctoGroundTruthCpmTest`).

## R4. What EMPTY looks like

- **Decision:** `seq = 0`, `tNanos = 0`, `valid = false`, all facts 0, and status `NOT_INITIALIZED`.
- **Rationale:**
  - Never null (FR-008).
  - `NOT_INITIALIZED` is the board's own word for "no data yet".
  - Producers start counting `seq` at 1, so `seq == 0` always means empty.
- **Alternatives considered:**
  - `null`: violates FR-008.
  - `INVALID`: that's a status the board can really report, so empty would be indistinguishable from a bad read.

## R5. Same-read matching across three independent slots

- **Decision:** The producer gives every sample from one board read the same `seq`. Three `volatile` writes aren't atomic as a group, so a consumer reading during a publish may see, say, PodCounts at seq n+1 and OctoImu at seq n. The contract says: compare `seq`, and if they differ, read again or use the older pair. No grouping object.
- **Rationale:** Darren asked for the facts to be separate slots, not hidden inside one board sample. `seq` keeps "same instant" information without regrouping them.
- **Alternatives considered:**
  - A single `OctoRead` holding all three, swapped atomically: Darren rejected it, since it hides pod counts inside a board object.
  - A lock around the three writes: costs every reader, for a case `seq` already detects.

## R6. Reset placement

- **Decision:** This feature provides `SharedData.resetRawSensors()` only.
- **Recommendation for the producer spec:** call it as the first line of `OpModeUtilities.startOdometry`, unconditionally, before the executor starts.
- **Rationale:**
  - **Scope:** Darren limited this feature to SharedData, and with no producer there's nothing stale to clear.
  - **Placement:** TeleOp calls `startOdometry(..., null)` to reuse auto's odometry, which skips the singleton clearing, so a reset inside that `if` would miss the benchmark → TeleOp case (spec US3).
  - **Order:** running the reset before the executor starts keeps the single writer (FR-009) intact.
- **Alternatives considered:**
  - Wiring the call in this feature: outside the agreed scope, and it guards nothing yet.
  - Resetting only on fresh start: misses US3.

## R7. Null guard on setters

- **Decision:** Setters reject `null` with `Objects.requireNonNull`.
- **Rationale:** One line, and it makes "never null" hold even against a buggy producer.

## R8. Proving "no torn reads" in a unit test

- **Decision:** A reflection test asserts that every field of the four classes is `final` and that each class is `final`. A round-trip test asserts that a held sample is unchanged after a newer publish.
- **Rationale:** With final fields plus a volatile publish, a torn read is impossible by construction. The reflection test is deterministic and catches the only way to break it: someone adding a non-final field. A multi-thread stress test would be flaky and add nothing.
- **Alternatives considered:** A two-thread stress test with invariants: nondeterministic, and slow on CI.
