# BIOBUZZ robot code handoff

For: a Fable 5.2 orchestrator session in this repo. Owner: Ken (ask him live when the rules below say to).

## Goal
Get the BIOBUZZ (2026-27) robot code as close to working as possible before the robot is finished, so first power-on is tuning, not writing. Work by editing last year's (DECODE) modules in place. The simulator is OUT of scope this pass; a coworker wires it later from `teleop-to-sim-handoff.md`, which you write at the end.

## Hard rules (and why)
1. **Every new class copies an existing class's pattern.** Before writing a class, name the existing class it is modeled on (in the PR/commit notes). If nothing in the repo is a fair model, it is a new concept: stop and ask Ken. Why: the code must stay readable to the students who maintain it.
2. **Reuse, never re-implement.** Use `MathFunctions`, `Vector`, `Point`, `Position`, `KMotor`, `KServo`, `KCRServo`, `KActionSet`, `KServoAutoAction`, `WaitAction`, `OpModeUtilities`, `SharedData`, `KLog`, `KGamePad`, and the config classes (`ModuleConfig`, `OdometryConfig`, `ShooterConfig`, `TurretConfig`, `BeamBreakConfig`, `IntakeConfig`, `AprilTagConfig`, etc.). Search before writing any helper. Example: `BeamBreakPosition.IntakeSide {A, B}` already exists; do not create a second side enum.
3. **Edit in place, do not duplicate.** `Shooter` keeps its name and drops to one motor. `Turret` keeps its name and becomes a servo. Delete what no longer exists (`Tilter`, `DriveBrake` + brake actions, second shooter motor, turret motor/PID code, their tests and configs). Last year's code is safe on branch `decode-25`.
4. **Hardware layer owns safety, policy layer owns choices.** Interlocks live inside module methods so no caller can violate them. Behavior that may change later (which side intakes, feed order, timings) lives in one swappable place so a change is a few lines, not a rewrite. Do not encode situations as a growing enum of modes.
5. **No sim work**, but keep `TeamCode/src/test` compiling with the smallest possible edits so `./gradlew :TeamCode:testDebugUnitTest` stays green. Do not touch `sim/`.
6. **Do not touch others' work.** Master has uncommitted files from teammates (biobuzz autos, `AimPoint`, `ShooterGridConfig`, etc.) and `handoff.md` is a teammate's vision handoff. Work in a git worktree on a new branch `biobuzz-robot` off master. Copy this file into the branch.
7. **Placeholders are explicit.** Any value not measured (servo positions, ports, timings, ratios) gets `// TODO-measure` and goes on the checklist in `teleop-to-sim-handoff.md`.

## Commits: max 3, one per milestone
Each commit must compile and pass unit tests so reverting to it is safe.
1. **Hardware**: configs, hardware map names, modules, single-module actions, unit tests, this doc + a one-line pointer in `CLAUDE.md` ("Robot code plan: see docs/biobuzz-robot-handoff.md").
2. **Behavior**: intake controller, shoot action, TeleOp, per-subsystem test OpModes, shooter PIDF baselines + interpolation collector.
3. **Auto + handoff**: `AutoDecider` moves wired to real actions, `teleop-to-sim-handoff.md`.

## Agent roles
- **Fable 5.2 (you)**: plan, split work, keep a decision log, ask Ken. Do not write large code yourself.
- **Sonnet 5.5** (`Agent`, model sonnet): codebase search. For each new piece, report which existing class to copy and which helpers to reuse.
- **Opus 5.5** (model opus): implement one subsystem at a time. A different Opus agent that did not write the code reviews it against the hard rules (pattern source named, no duplicate helpers, interlocks in hardware layer, placeholders marked) before each milestone commit.

## Robot facts
- Axes: odometry side is the **front**; +X straight ahead, +Y to the right. Intake side A = front (+X), B = back (confirm against `BeamBreakPosition` comments, keep consistent).
- Drivetrain: 4 mecanum motors, OctoQuad + 3 goBILDA odometry pods (unchanged). No brake servo.
- `OctoConfig` is tuned (counts/mm, IMU scalar, mirror from 2026-10-03; TCP offsets and track width updated from CAD on 2026-11-16 after the pods moved, pending a spin check). Do not edit it; every value there has a dated measurement behind it.
- Ports: 8 motors (4 drive, 2 intake, 2 shooter), 6 servos (2 intake pivots, stopper, hood, turret, flowerMech).
- **Intake** (double sided, independent): each side has its own motor and its own pivot servo. That motor drives the side's intake wheels AND its 2 transfer wheel sets. Spring loaded to ground. Balls stack from the outside in toward the center, then up to the turret.
- **Stopper**: servo that holds balls just before the shooter. Opening it while feeding shoots. Running intake against a closed stopper is OK briefly; too long stalls the motor.
- **Shooter**: two 6000 RPM goBILDA motors on one shaft (second added 2026-12-27; same power to both, RPS from the first), chain to 6x 72 mm flywheels (3 per side) with 4 goBILDA flywheel weights. Deflector design, no counter-roller. `KMotor.getRPS()` is motor-shaft RPS.
- **Hood**: servo, about 30 to 40 degrees of travel.
- **Turret**: one servo (new model, same pattern as `Stopper`), no encoder. Can mechanically turn about 360 degrees; keep it simple: aim from odometry, map heading to servo position, clamp to range, no wrap logic.
- **Turret gearing (changed 2026-12-24, was 60T -> 20T, 37T -> 92T)**: two Axon MAX, each 60T -> one shared 24T, same shaft 50T -> 84T turret ring. Two external meshes, so the turret turns the same way as the servo (`SERVO_DIRECTION = 1`, verify on robot: positive turret deg = clockwise from above). `turretDeg = servoDeg * (60/20) * (37/92)` = servoDeg * 1.2065, so the 355 deg servo covers a full turn (clamped to +-180). `Turret` sets the servo PWM range to 500-2500 us (REV default 600-2400 only reaches 90% of the Axon's range). A brief 37T->92T single-mesh assumption (0.4022) made the turret overshoot ~3x and look like it turned the wrong way. `Turret.setAngleRad/Deg()` converts: `servoPos = zeroPos + dir * turretDeg / ratio / SERVO_RANGE_DEG`, clamped to the reachable turret range (log when the target is out of range); `getAngleRad()` returns the last commanded angle (no encoder). `KServo` already stores `rangeDegrees`; reuse it, do not add a second range field. Unit test the round trip deg -> pos -> deg.
- **Limelight 3A** on the turret: re-zero odometry and goal status only (existing `ResetOdometryToLimelight` / `LimelightAprilTagCamera`). Ball camera (Arducam) is out of scope here.
- **Flower mech**: one servo arm on one intake side (which side is undecided: make it one config constant). Pivots down in auto or teleop; driving into a Flower knocks its balls into the intake.
- **Ball sensing**: beam-break array only, about 6 sensors, count and positions still changing. `BeamBreakArray` already handles a double-sided array with a plausibility pass; make it generic to any count/positions from config instead of rewriting it. No color sensors.
- Capacity: 4 balls.

## Architecture (agreed)
| Layer | Class | Pattern source | Owns |
|---|---|---|---|
| Hardware | `IntakeModule` (2 instances, A and B, each with its own `IntakeModuleConfig`: `IntakeConfig.SIDE_A` / `SIDE_B`) | `Stopper` / `Tilter` | motor, pivot servo, `lower()`, `raise()`, `run(power)`, `stop()`, `isDown()`. If the flowerMech is on this side, `raise()` raises the flowerMech first |
| Hardware | `Flower` | `Stopper` | one servo; refuses to go down unless its side `isDown()` |
| Hardware | `Intake` | existing module | both modules + beam-break state; both-side `run(power)`, `runRPS(rps)`, `lower()`, `raise()`, `isAtRPS()`; `getModule(IntakeSide)`, `getModuleFacing(direction)` |
| Policy | `IntakeController` interface | `DriveController` | decides which side runs each loop |
| Policy | `DriveDirectionIntakeController` | `FieldOrientedDrive` | robot-frame X velocity (deadband + hysteresis) picks the side: that side lowers and runs, the other side raises; at capacity both stop and raise |
| Action | shoot `KActionSet` | `PushBall` / `ShootAllAction` | default: (intakes already stopped at 4 balls) wait RPS ready + turret aligned, run feed briefly, open stopper, feed side A, wait, feed side B, close stopper. Order = `setDependentActions` lines, timings in `IntakeConfig` |

Two instances of `IntakeModule` is deliberate: the hardware is identical, so duplicated behavior would be the bug. Side-specific behavior lives in the controller. Changing "other side raises" must be about one line; a new strategy (driver assist, ball-aware) is a new controller class plus one line in TeleOp.

**Flower interlock (critical):** the flowerMech may be down only while its intake is down. If that intake raises for any reason while the flowerMech is down, that is a fault. Enforce it inside `IntakeModule.raise()` and `Flower.lower()`, and unit test it.

## Shooter specifics
- **Ball types**: POLLEN 2.8 in, NECTAR 3.6 in, no way to tell them apart yet on the robot. On the field, the Arducam finds them: `BallVision.start(hardwareMap, Detector.TFLITE | COLOR_BLOB, false)` publishes `SharedData.getBallInformation()` (RedDecideAuto, RedThreeTipSoloAuto), and `VisionPickupAction` is V1 pickup: look once, drive straight through the best pile with the intake on, stop when `IntakeFullDetector` (intake motor current, tuned with `IntakeMotorTest`) says full; in AUTO the body stays `AUTO_MIDLINE_MARGIN_MM` short of the center line. V2 (multi-pass + `BallMemory`, beam-break count) is `setMaxStops(>1)` (design: `docs/superpowers/specs/2026-11-22-vision-pickup-design.md`). Nothing tells ball types apart once they are inside the robot. Shoot all at the same RPS/hood per distance. Problems seen: exit power differs by type, and NECTAR shots sag robot voltage. Only 4x POLLEN is somewhat consistent today.
- **Voltage compensation already exists but is commented out** in `KMotor.goToRPS` (`DEFAULT_VOLTAGE / voltage`). Re-enable it behind a `ShooterConfig` flag rather than writing new code; voltage is read in `KOpMode` into `SharedData`.
- **PIDF baselines** in `ShooterConfig` (one motor now): start from last year's `kp = 0.085, ki = 0, kd = 0, kf = 0.01148`. Mark kf `TODO-measure` and make the existing `MotorPowerRPSDataCollector` the way to measure it (kf = steady power / steady RPS at ~0.8 power, full battery). Expect a slightly higher kf and slower recovery than last year because one motor now spins 6 wheels + 4 weights.
- **Chain is 1:1 (confirmed by Ken)**, so flywheel RPS = motor RPS and `KMotor.getRPS()` needs no conversion. Ceiling is about 1/kf, roughly 87 RPS at 12 V loaded (free speed ~100). Keep shooting setpoints at or below ~70 RPS so the PIDF has headroom to recover between balls and under NECTAR voltage sag. If far shots need more than that, tell Ken: it is a gearing change, not a code fix. Clamp `MAX_RPS` in config accordingly (TODO-measure).
- **Interpolation**: replace `ShooterInterpolationConfig.shooterData` with an empty table (guard the lookup so an empty or one-row table returns a safe default instead of crashing). Keep `IShooterPredictor` / `ShooterInterpolationDataLookup`. Revive the commented-out `test/shooter/ShooterDataCollector` as the collector: dashboard-tunable RPS and hood, shows odometry distance to target, a button logs distance/RPS/hood/hit-or-miss to CSV via `ShotLogger` / `KFileWriter`. Rows go straight into `shooterData`.
- Add a zeroed per-ball-type RPS/hood offset in config, unused until ball typing exists. Optional hardware idea to mention to Ken, do not build: one beam break at the stopper between 2.8 and 3.6 in high would detect NECTAR only.

## Logging (every subsystem)
Why: on the real robot, logcat grep is the fastest way to see what each subsystem did and why. Every module, action, controller and test OpMode logs through `KLog` only (no `Log.d`, no `System.out`, no telemetry-only debugging).
- **Tags are `Group_Thing`** so one grep gets a layer or a whole flow: `Robot_<Module>` for hardware modules (`Robot_Intake`, `Robot_Flower`, `Robot_Stopper`, `Robot_Shooter`, `Robot_Hood`, `Robot_Turret`, `Robot_BeamBreak`); `Shooting_<Action>` for the shot flow (`Shooting_ShootAction`, `Shooting_ShooterReady`, `Shooting_PushBall`); `Intaking_<Thing>` (`Intaking_IntakeController`, `Intaking_RunIntake`); `Vision_<Thing>` (`Vision_Limelight`, `Vision_OdoReset`); `Auto_<Thing>` (`Auto_Decider`, `Auto_Path`). `grep Robot_` = all hardware, `grep Shooting_` = one full shot end to end, `grep Robot_Turret` = one module. Keep tag strings as constants next to each class.
- **Log state changes and decisions, not every loop.** E.g. side switched A->B and why (velocity, deadband), pivot lowered/raised, flowerMech blocked by interlock, stopper open/close, shot fired (RPS dip), action start/done/timeout, beam-break count changed, turret target clamped. Per-loop numbers (RPS, servo targets) only behind the existing `KLog.isDebug()` gate.
- **Use the `Supplier<String>` overload** (`KLog.d(tag, () -> ...)`) for anything with string building, so disabled logs cost nothing in the loop, as `Shooter` already does.
- **Same line format inside a tag**: `key=value` pairs (e.g. `side=A event=lower reason=driveDir vx=312`) so logs can be grepped and parsed into CSV without regex gymnastics.
- **Faults use `KLog.e`** (interlock violation, stall timeout, sensor unreliable per `BeamBreakArray.isCountReliable()`, out-of-range turret target).
- List every tag and its key events in `teleop-to-sim-handoff.md` so the sim and humans use the same vocabulary.

## Ask Ken live (do not decide alone)
- Feed order and timings inside the shoot action (run intake into a closed stopper first, or start feeding when it opens).
- Intake side-switching details (deadband, what happens when stopped, driver override buttons).
- Which side the flowerMech is on, gamepad mapping (start from last year's `decode/TeleOp`).
- Servo models and ranges, hardware map names if unsure.

## Build order
1. Configs and hardware map names (placeholders marked).
2. Modules: `IntakeModule`, `Intake`, `Flower`, `Stopper` (keep), `Shooter` (one motor, voltage flag), `Turret` (servo), hood, generic beam breaks. Delete obsolete modules.
3. Small actions per module (lower, raise, run, stop, open/close, aim, spin up), modeled on existing actions.
4. `IntakeController` + `DriveDirectionIntakeController`.
5. Shoot `KActionSet`.
6. TeleOp rewired to the new modules.
7. One test OpMode per subsystem (`test/` has the patterns) so each part is a 5-minute check on the real robot.
8. Unit tests for pure logic: flowerMech interlock, side selection, beam-break counting with N sensors, turret heading-to-servo mapping, empty interpolation table.
9. Shooter PIDF baselines + interpolation collector.
10. Wire `AutoDecider` moves (GET_FLOWER_*, intake, shoot) in the `biobuzz/` autos to the real actions.
11. Write `teleop-to-sim-handoff.md` at repo root: every changed/added/deleted module and action, the hardware map names, what the sim's fake hardware in `TeamCode/src/test/.../sim/` must change, and the full "measure on robot" checklist.

## Done means
Compiles; unit tests pass; each milestone reviewed by a separate Opus agent; no duplicate classes or helpers; every class names its pattern source; every subsystem logs through KLog with its subsystem tag; every placeholder is on the checklist; at most 3 commits on `biobuzz-robot`, not merged (Ken merges).

## Decision log
Decisions made during execution (owner answers and orchestrator rulings).

**Overrides of this handoff (owner instructions)**
- No `biobuzz-robot` branch and no worktree: milestone commits go on local `master`; the owner pushes once at the end.
- Top-level `sim/` is not touched. Sim Java under `src/test` gets compile-only edits; sim-run tests that need new fake hardware are `@Ignore`d and listed in `teleop-to-sim-handoff.md`. `SimHardware` is unchanged.

**Owner answers ("Ask Ken live")**
- `stash@{0}` is left as is. Work starts from `f4deb18c`. 23 untracked files that only compiled against the stash were moved to `~/biobuzz-untracked-backup-2026-11-15/` (same relative paths).
- Old DECODE autos under `decode/auto/` are kept, marked `@Disabled`, and edited only enough to compile. They are the layout to copy. Tuning OpModes are ported to the new robot; ones not worth porting are deleted.
- Shoot feed order: no pre-feed. Open the stopper, feed side A, wait (configurable), feed side B, close the stopper.
- Inside the drive deadband, the last selected side stays down and running. Side A is the default before any motion.
- Intake overrides: gamepad 2 right trigger = stop, right bumper = reverse. Nothing else.
- Flower is on side A (front). Gamepad 2 B toggles it.
- Turret servo travel: 355 deg placeholder (`TODO-measure`). The turret target clamps to ±180 deg.
- Device names: motors `shooter1`, `shooter2` (added 2026-12-27), `intakeA`, `intakeB`; servos `intakePivotA`, `intakePivotB`, `turret`, `flowerMech`. `stopper`, `hood`, drive, `limelight`, `octoquad` are unchanged.

**Orchestrator rulings (milestone 1)**
- `Turret` keeps its `getInstance` / `setInstanceNull` shell so about 20 callers do not change. `getAngleRad()` returns the last commanded angle; `isMoving()` is the `KServo` travel-time estimate.
- `TurretConfig.TURRET_OFFSET_DEG` is a static Dashboard value, so it persists across OpModes; autos zero it at start.
- Interlocks live in the hardware layer: `Flower.lower()` refuses unless its side `isDown()`; `IntakeModule.raise()` raises the flowerMech first and holds the pivot until the flowerMech is up. A pending raise completes only when `update()` or `raise()` is called again, so the milestone 2 controller must call `intake.update()` every loop.
- Each side's pivot is commanded raised at init (the side is spring loaded down and would exceed the starting size).
- `ShooterInterpolationDataLookup` no longer shares a static list (each `new Shooter` used to append another copy) and returns a safe default for empty and one-row tables.
- `KMotor.goToRPS` voltage compensation is back on; its strength is `ShooterConfig.VOLTAGE_COMP_EXPONENT` (0 = off, 1 = full).
- `RunIntake` stall handling was removed: `STALL_POWER` equalled the only power callers used, so it did nothing.
- The hardware class `IntakeSide` shares its name with the enum `BeamBreakPosition.IntakeSide`; the enum is written qualified where both appear.
- Beam breaks: `BeamBreakConfig.SENSORS` is an ordered list (A end to B end) of device name, side and threshold; 6 placeholder sensors, capacity 4, all `TODO-measure`. `BeamBreakPosition` is now a value class (the nested `IntakeSide {A, B}` enum is kept). Each blocked sensor counts as one ball, capped at capacity. This is a placeholder: once sensor spacing is measured against both ball diameters (POLLEN 2.8 in, NECTAR 3.6 in), revisit it (one NECTAR may block two beams).
- Review, milestone 1: the turret is not wrapped at ±180 deg, because this handoff says "no wrap logic". A goal directly behind the robot can make it swing a full turn; `Turret.isMoving()` tracks its own busy-until time so a shot does not fire mid-swing.
- Review, milestone 1: until the milestone 2 `IntakeController` exists, the intake-running actions lower both sides when they start, so live OpModes do not spin rollers in the air.
- Moved to milestone 2: `IntakeConfig` `@Config` with per-side feed time, wait between sides and side-switch thresholds (they have no caller until the controller and the shoot flow exist). The deferred review minors are listed in `teleop-to-sim-handoff.md`.

**Orchestrator rulings (milestone 2)**
- `DriveController`'s concrete pattern source is `FieldOrientedDriveAction` (the `FieldOrientedDrive` class is commented out); `DriveDirectionIntakeController` follows it.
- Odometry velocity is field frame in mm/ms. The controller rotates it by heading into robot-forward mm/s (`vx·cosθ + vy·sinθ`, ×1000) before picking a side.
- Side selection uses one threshold with keep-last (`> +T` → A, `< −T` → B, otherwise keep the last side, A by default). The keep-last band is the deadband/hysteresis. The unselected side stops and raises; that is the one line to change if both sides should stay down.
- GP2 B is now the flowerMech toggle. The old GP2-B odometry-turret-align toggle is gone: odometry align is always on, and GP2 X still toggles turret align overall. The driver's flowerMech intent survives side A being raised: the interlock lifts the flowerMech, and TeleOp lowers it again once A is back down.
- The interim `intake.lower()` in `RunIntake` / `RunIntakeTime(both)` stays for the autos until milestone 3. TeleOp no longer uses `RunIntake`.
- Shoot flow: no pre-feed. `PushBall` = intake stop → open stopper → feed A → wait → feed B → close stopper. Feeding happens with both sides raised (the controller raises at full); the transfer wheels share the motor, **confirm on robot (Ken)**.
- Feed RPS hold (2026-11-24): `PushBall` feedA/feedB run `IntakeModule.runRPS` (kF*target + kP*error in transfer motor RPS, voltage-scaled, per-side gains `IntakeConfig.SIDE_A` / `SIDE_B` `.kF`, `.kP`) when `FEED_RPS > 0`; pre-feed stays open loop. RPS uses `ModuleConfig.INTAKE_TICKS_PER_REV` (103.8, goBILDA 1620 rpm, ~27 RPS free), not the hub config's motor type, which read wrong (~0.7 RPS at full). Measure kF free running (no balls): measured against the closed stopper it came out ~2.5x too high, so the loop overdrove and target changes barely moved the speed. Tune per side in `IntakeTest` (X = hold selected side, B = both; kF est + dip telemetry), then retune `FEED_A_MS`/`FEED_B_MS`. `RPSPredictionDataCollector`: RT and shots both use `FEED_RPS` (LT+Y/X steps it).
- `ShooterReady` logs are retagged to `Shooting_ShooterReady`. `ShootAllAction` logs use `Shooting_ShootAction`.
- `ShooterDataCollector` writes rows ready to paste into `ShooterInterpolationConfig.shooterData` through `KFileWriter` instead of `ShotLogger`, because `ShotLogger` has no hit/miss and a different column set.
- New `TODO-measure` for the milestone 3 checklist: `IntakeConfig.FEED_A_MS` (400), `FEED_B_MS` (400), `WAIT_BETWEEN_SIDES_MS` (150), `SIDE_SWITCH_VX_MM_PER_S` (100); `ShooterConfig.kf` from `MotorPowerRPSDataCollector` at ~0.8 power on a full battery.
- Review, milestone 2: the new `PushBall` feed is ~950 ms per shot (was 500 ms), and the per-side `RunIntakeTime` does not lower the pivots, so the autos' preload shot feeds with both sides raised. **Ken: confirm raised-pivot feeding (including the preload shot) on the robot, and re-check `RedDecideAuto` time budgets in sim.** `IntakeConfig.shootTimeMS` no longer has a caller.
- Review, milestone 2: `MotorPowerRPSDataCollector` computes kf as effective power (after voltage compensation) / RPS, so it matches what `KMotor.goToRPS` applies.

**Orchestrator rulings (field/targeting/TeleOp plan)**
- Pass polarity: `FieldConfig.passTargetForSide(robotY)` targets the half of the field opposite the robot (y mirrored about `HIVE_CENTER`), no alliance flip, because per-alliance frames already make alliance polarity +1. Veto if alliance polarity was meant.
- TeleOp shots never fire on timeout: `ShooterReady` / `TurretReadyTeleOp` take a timeout; a timeout aborts `ShootAllAction` without feeding (`event=abort reason=timeout`). Auto constructors keep fire-on-timeout. GP1 LB is a press edge.
- Flower deploy gate: `AutoToBallsPathingAction.shouldLowerFlower` (arm up, side down, distance >= `FLOWER_DEPLOY_CLEARANCE_MM`). Arm already down at start is not redeployed; too close means skip the arm (`event=flowerSkipped reason=tooClose`). `useFlower` is now a `Point flowerMech` (null = not a Flower pile).
- `FieldConfig.flowerPilePoint` / `nearestFlower` hold the pile logic shared by auto and TeleOp. GP1: X flowerMech assist (while pending TeleOp skips intake/flowerMech/idle-stop; stick input cancels), Y pass, LB hive shot, LT stop, RB slow.
- AprilTags: manual IDs per alliance and Cell. Limelight pipelines need reconfiguring for 36h11 IDs 30-45. (Superseded below: poses now come from manual geometry.)
- TeleOp now counts balls (`BeamBreakCountAction`), has a Blue variant, and the manual zero cannot snap odometry to (0,0,0).
- `DecideParams` (untracked teammate file) duplicates `FieldConfig.FLOWER_BALL_OFFSET_MM`; not touched.
- Cleanup: `PathPlanning.turnCostMm` uses `MathFunctions.angleWrapRad`; `BallInformation.distanceTo(Point)` uses `MathFunctions.distance`; `PickupPlan.normalizeDeg` is kept because it wraps to (-180, 180] while `angleWrapDeg` leaves -180 as -180. Deleted `KPTuning`, `PIDIterativeLearning`, `ShooterRPSTest`, `ShooterMotorTest` (no references).
- New `TODO-measure` items are listed in section 5 of `teleop-to-sim-handoff.md`.

**Orchestrator rulings (Limelight + SOTM pass, 2026-11-17)**
- BIOBUZZ tags sit under tipping CELLs, so the DECODE 2D wall-tag chain (tag orientation, `TagPoseFilter`, goal offset) is replaced by `HiveStateDetectionAction`: tag position in the camera + odometry heading (MegaTag2 idea). Each tag has a CELL-up and a CELL-down 3D point from manual geometry (`AprilTagConfig.tagFieldXYZ`, VERIFY); the measured tag height picks one, which gives both the robot x/y and the goal state. All 16 tags localize; only our own CELL tags set the goal state. Re-zero keeps the IMU heading and needs a fix under `MAX_FIX_AGE_MS`.
- Goal state is the last sighting (`SharedData.getHiveUpCell`). Only the up CELL scores: GP1 LB on the end whose CELL is seen down passes instead (`TeleOpRed.isOurCellDown`). The pass is a low flat shot under the Hive, aimed through the gap between the legs and clamped 1 m inside the walls (`FieldConfig.passTarget`).
- Removed DECODE goal-aim plumbing: `LimelightPos`, `SharedData` raw/unfiltered Limelight positions, `ShooterRun` limelight distance, `AprilTagConfig` goal offsets/field layout. `TagPoseFilter` / `AprilTagFieldLayout` (Vu's) are left in place, now unused by the action.
- SOTM: launcher offset = `TurretConfig.ROBOT_REL_TURRET_POINT` (was a second zeroed copy). Removed the SOTM shortcuts that marked `TurretReadyTeleOp` and `ShooterReady` done while unaligned / below RPS. `SOTMClosedLoopTest` flies the ball from the true robot state through the real fit + solve + turret math.
- Renamed `TurretConfig.TRIM_DEG` to `TURRET_OFFSET_DEG`.
- The AprilTag thread sleeps 10 ms per pass instead of busy-spinning on the same Limelight frame.
- Limelight pipeline: 36h11, tag size 82.55 mm. Device config, not code.

**Targeting fixes (2026-11-22)**
- `ShooterConfig.TARGET_POINT_1/2` are the only Cell aim points (A = (1466.8, 2189.8) high y, x/y were swapped; B = (1466.8, 1391.9)). `FieldConfig.a/bTargetPoint` deleted. `TARGET_SWITCH_Y_MM` = Hive center 1828.8.
- `HiveStateDetectionAction` turns the camera by `+turretAngle` (was `-`, so every off-center re-zero was wrong by hundreds of mm).
- Static aim and shot distance are measured from the turret pivot (`Turret.launcherPoint`), same as SOTM, so the distance table means the same thing with SOTM on or off. A pass never uses the SOTM solution.
- `ShooterDataCollector` is now the kF/kP tuner (no turret); `RPSPredictionDataCollector` fills the shot table. Rigid autos keep per-trip RPS by Cell; the turret follows `SharedData.getTargetPoint()`.
- Open: `HiveStateDetectionAction` skips opponent tags, but `blue_opponentTagsLocalizeButSayNothingAboutOurGoal` (and the 2026-11-17 ruling) expect all 16 to localize. Owner call.
