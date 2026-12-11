# Research: TwoTipSoloGardenSplit

## R1. How to shoot only 2 of 4
- **Decision**: `ShootAllAction.setShootTimeMs(ms)` → `shootTimeWait.setWaitTimeMS(ms)`. Garden shot uses Dashboard `PARTIAL_SHOOT_MS` (TODO-measure).
- **Rationale**: ShootAllAction already ends the feed on a timer (`IntakeConfig.shootTimeMS`, 1000 ms). There is no ball counter: the beam breaks are not on the robot, and no action detects shots by RPS dip (`ShotLogger.getShotCount` counts logged rows, not balls). Same shape as the existing `setShooterReadyTimeoutMs`.
- **Alternatives**: RPS-dip ball counter (new logic, untested, needs its own tuning; later if the timed window proves inconsistent). Beam-break count (hardware not there).
- **Risk (Darren, 2026-12-10: harmless)**: if the window ends on ball 3, the stopper just pushes it back down. Only tuning needed.

## R2. When does an arm move count as done?
- **Decision**: no extra settle waits.
- **Rationale**: `KServoAutoAction` is done when `KServo.isDone()`, which waits the estimated travel time plus a safety margin. A drive that depends on it starts after the arm has moved.
- **Caveat**: FlowerMech's javadoc describes CR mode, but every auto drives it with `getServo().setPosition(UP/LIFT/DOWN)`. That is existing behavior; this auto follows the autos.

## R3. FullFlowerAction vs inline
- **Decision**: inline, with one private builder in the OpMode used for both flowers.
- **Rationale**: in FullFlowerAction, `armDownAtFlower` and `moveStraightToIntake` both depend only on `goToFlower`, so the arm drops while the push-in is already driving. It also does an extra LIFT → DOWN. Flower 1 also needs a drive away before the arm drops. TwoTipSoloAuto uses FullFlowerAction, so it stays unchanged.

## R4. Interlock
- **Decision**: rely on the back intake staying down.
- **Rationale**: `KServoAutoAction` on the raw servo bypasses `FlowerMech.lower()`'s check. Trip 0 lowers the back intake. `IntakeStop`, `IntakeRun`, `IntakeFullAction`, `ShootAllAction` and `Intake.stop()` never call `raise()`. Only `IntakeModule.raise()` / `Intake.raise()` do, and this auto never calls them.

## R5. U-return geometry
- **Decision (Darren, 2026-12-10: x 900–1000)**: `uTurn` (own path, angle-locked) straight across at y 2300 to (750, 2300, -90°), turning on the way (Darren: no extra U), then `uDescend` (900, 900) → (300, 300, -90°). Only a path's last point is angle-locked (headings interpolate along segments), hence two paths.
- **Rationale**: the low-x leg's outer face is x 1165; the lean grows the leg box inward, not toward the robot. Measured reach 278 back / 188 side / 336 corner (CORNER_ZERO_POSITION). Turning at x ≤ 750 reaches ≤ 1086; descending at x ≤ 857 in the Hive band facing -y reaches ≤ 1058, clear. Turning beside the Hive would reach ~1200 and hit. Below y 1298 the Hive is no obstacle.
- **Parking zone** (Darren): x 0..300, y 600..1200. Flower 2 path waypoint moved to (700, 900) so turning reach 303 stays clear of x 300.

## R6. Force park
- **Decision**: a small KActionSet: arm UP → pursuit (U_MID_POINT → CORNER_PARK_POS) → arm DOWN. Add `driveTrain.setPower(0)` where force park triggers.
- **Rationale**: the old target (300, 1100) is inside the parking zone, and the old force park drove with the arm wherever it was. The auto actions stop being updated at the trigger, so the drive keeps its last power until something sets it. With the arm stowing first, the drive must be zeroed explicitly.

## R7. Time budget
Five shots and two flowers in 30 s is unmeasured. Force park at 27.3 s is the expected ending until a run says otherwise.
