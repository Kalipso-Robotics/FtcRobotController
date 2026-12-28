# Auto simulator handoff: auto structure, action framework, robot, field

For: an agent building an **auto simulator / auto editor** that lays out an FTC autonomous for the BIOBUZZ (2026-27) robot and **exports Java**, either as a section of actions or as a whole `@Autonomous` OpMode, that drops into this repo (`Kalipso-Robotics/FtcRobotController`, code under `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics/`, called `K/` below).

Everything here was read from the code on 2026-12-20 (master `6b6c770a` plus local edits). Values marked **PLACEHOLDER** or **TODO-measure** have not been measured. Don't treat them as truth, and keep them editable in the sim.

> Build status (checked 2026-12-20): `./gradlew :TeamCode:compileDebugJavaWithJavac` passes, and the section 7 example compiles as is when pasted as its own class. So a compile is a valid first check for exported code. `AdaptiveHiveSoloAuto` is still a work in progress in behavior, even though it compiles.

---

## 1. Frames and units (read first: the main codegen trap)

| Thing | Unit / convention |
|---|---|
| Distances | **mm** everywhere |
| Time | **ms** everywhere (`WaitAction(ms)`, timeouts) |
| `new Position(x, y, theta)` | theta in **radians** |
| `path.addPosition(x, y, headingDeg)` | heading in **degrees** (converted inside, `IPurePursuitAction:14`) |
| `path.addPosition(x, y, headingDeg, pXY, pAngle)` | degrees |
| `path.addPosition(Position p)` | p.theta in **radians** (stored as is) |
| `new Point(x, y)` | mm, no heading |
| Servo positions | 0..1 |
| Motor powers | -1..1 |

**Rule for generated code:** emit waypoints as `addPosition(x, y, headingDeg)` with a literal degree value. Use `new Position(x, y, Math.toRadians(deg))` only for named poses (start, park, shoot spots) and pass those with `addPosition(Position)`. The current example contains a latent bug: `getGoToFlower().addPosition(609.12, 1071.89, Math.toRadians(0))` passes radians into the degrees overload and only works because the value is 0. Don't copy that pattern.

**Field frame.** Each alliance has **its own frame**, and the two frames are rotated 180 degrees from each other (`K/configs/FieldConfig.java:10`):
- (0,0) is the corner of that alliance's own loading zone. RED: top-left of the manual's top view, +x right, +y down. BLUE: bottom-right, +x left, +y up.
- The field is symmetric under that 180-degree rotation, so **the same numbers are correct for both alliances**. The BIOBUZZ code has no alliance flip (`FieldConfig`, `ShooterConfig`, `SharedData` target picking and `passTarget` take numbers as they are), so a Blue auto would use the same coordinates with `allianceColor = BLUE`. That only changes the vision AprilTag IDs and the tag field map (Cell A tags 34–37 for RED, 42–45 for BLUE). No Blue BIOBUZZ auto exists yet: all 9 hard-code RED, so this is untested on the robot. (The old DECODE autos in `decode/auto/blueAuto` did mirror y; don't copy that.)
- `FIELD_MM = 142 * 25.4 = 3606.8` (a team choice; the official CAD is 3585.7, and the manual says about 144 in). Inside wall to inside wall.

**Heading.** A robot at heading θ faces the field direction (cos θ, sin θ). +θ turns from +x toward +y. `AprilTagConfig` describes this as "clockwise seen from above" because the Red frame has +y pointing down in the top view. Heading 0 = facing +x.

**Robot frame.** The origin is the robot centre (middle of the 4 mecanum wheels, the point odometry reports). **x = forward** (the front intake, side A, `IntakeSide.FRONT`), **y = right** (`AprilTagConfig.java:20`).

Don't trust heading comments in the autos. `TwoTipSoloAuto.ROBOT_START_POS` says "faces -y" but has θ = 0, which faces +x. The comment is stale.

---

## 2. Action framework

Source: `K/actions/actionUtilities/`. An auto is a **dependency graph (DAG) of actions**, not a list. Everything runs in one loop. Each loop, every unblocked, unfinished action gets one `update()` tick, so actions with satisfied dependencies run **in parallel**.

### 2.1 `Action` (abstract)
| Member | Meaning |
|---|---|
| `setName(String)` | Used in every log line (`ActionLifecycle`, `ActionBlocking`). **Make it unique and equal to the variable name.** The example breaks this (`trip1GoToGarden` is named `"trip3GoToGarden"`), and it makes logs hard to read. |
| `setDependentActions(Action...)` | **Replaces** the list. This action starts only after **all** of them are done. To depend on more, pass them all in one call. |
| `update()` | One tick; subclass work. |
| `updateCheckDone()` | Returns true if done. Returns false while blocked or disabled. |
| `getIsDone()` / `setIsDone(bool)` | Done flag; done never resets. |
| `setDisabled(true)` | Never runs again. The parent set's done check ignores it, and the set disables every action that depends on it (they do **not** run). |
| `precomputeWhileBlocked()` | Hook that runs while blocked (path planning uses it). |

### 2.2 `KActionSet extends Action`
A container. `addAction(a...)` adds children. Each tick it:
1. disables every child that depends (directly or transitively) on a **disabled** action, so a skipped branch takes its dependents with it;
2. ticks each child that isn't done, isn't disabled and has all its dependencies done, in `addAction` order;
3. repeats step 1, because a decision action may have disabled something this tick.

A set is **done when every non-disabled child is done**. A set can have its own `setDependentActions`, and it respects them even when it runs at top level. That is how a section plugs in: `section.setDependentActions(previousStep); auto.addAction(section);`.

Dependencies across sets work. A child of set A can depend on an action in set B, because dependency is only an `isDone` check on an object.

### 2.3 Branching
| Class | Use |
|---|---|
| `DecideBranchAction(BooleanSupplier p, Action match, Action noMatch)` | When it runs, asks `p` once and **disables** the branch it didn't pick. It doesn't run either branch. Add both branches to the same set, each depending on this action. Make this action depend on whatever check produces the answer. |
| `PickByHiveAction(Cell cell, Action whenUp, Action whenDown)` (`actions/autoActionsPath/`) | On its first tick: runs `whenUp` if `SharedData.getHiveUpCell()` equals `cell` **or is null** (nothing known counts as up), otherwise `whenDown`. It **runs** the chosen one inside itself. In the example, `notTipped` is `whenUp`. |
| `PickBySideAction(Action lowY, Action highY)` | Runs one of two actions depending on robot y vs `FIELD_MM/2` at start time. Use it after a branch that can end at either end of the Hive. |

**Both branches are always built at init**, so their paths get planned before START.

### 2.4 Small utility actions
- `WaitAction(ms)`: done after ms. `setWaitTimeMS(ms)` changes it before it starts.
- `KServoAutoAction(KServo servo, double pos)`: sets a servo, done after the estimated travel time.
- `SetAutoDelayAction(opModeUtilities, gamepad1)`: lets the driver pick a start delay in init.
- `DoneStateAction`: already done; a placeholder dependency.

(Full per-action catalog with constructors and done conditions: section 6.)

### 2.5 OpMode skeleton (`K/utilities/KOpMode`)
Every auto `extends KOpMode` and is annotated `@Config` (FTC Dashboard tunables) and `@Autonomous(name=..., group="Auto")`. Lifecycle used by the autos:
1. The OpMode's `initializeRobot()` first calls `super.initializeRobot()`. `KOpMode.initializeRobot()` clears the adaptive-path registry (`AdaptivePurePursuitAction.clearInstanceRegistry()`), resets static Hive state, and calls `initializeRobotConfig()`. The OpMode overrides that to set `allianceColor` (default RED) and `SharedData.setAllianceColor`.
2. The rest of the OpMode's `initializeRobot()`: modules (`DriveTrain`, `IMUModule`, `Intake`, `Shooter`, `Stopper`, `Turret`, `FlowerMech`), `OpModeUtilities.startOdometry(..., ROBOT_START_POS)`, `TurretAutoAlign`, `SharedData.resetHiveState(Cell.A)`, Limelight `startAprilTagDetection(turret)` (if `USE_LIMELIGHT`), flower arm up, `BallVision.start(...)`. `runOpMode()` is written in each auto; `KOpMode` has none.
3. `runOpMode()`: build the action graph, then the init loop (driver picks the delay while `AdaptivePurePursuitAction.runPrecomputeStepForAll()` plans every path), `waitForStartPrecomputingPaths()`, then the main loop.
4. Main loop, each tick: `clearBulkCache()`, `intake.update()` (**required**: intake interlocks finish here), `turretAutoAlign.updateCheckDone()` (the turret only moves while this runs), then `auto.updateCheckDone()`. Once `matchTime >= 30000 - FORCE_PARK_MS_LEFT` (2700), it stops shooter, intake and turret and runs only `forcePark`.
5. `cleanupRobot()`.

---

## 3. Paths

`IPurePursuitAction` (abstract, `K/navigation/`) has two implementations:
- **`AdaptivePurePursuitAction(driveTrain)`**: the default in every BIOBUZZ auto. It injects points along the path, smooths it, and builds a velocity profile before driving (planning runs during init via `runPrecomputeStepForAll()`).
- `PurePursuitAction(driveTrain)`: the older follower. It plans nothing and is used once, in the example's tipped branch.

**No obstacle avoidance.** The follower drives smoothed straight lines between the waypoints you give it. Detours around the Hive legs and flowers are the author's job, so the sim should check every segment against the obstacles in section 4. (`navigation/PathPlanning` does plan detours around the Hive. It is used by `AutoToBallsPathingAction`, the `cvv2` vision routes and `RedSmartSoloAuto` (`PathPlanning.forFieldAuto`), but never by `AdaptivePurePursuitAction` itself, and `TwoTipSoloAuto` doesn't use it.)

| Call | Meaning |
|---|---|
| `addPosition(x, y, headingDeg)` | Append a waypoint. The robot's start pose is waypoint 0 implicitly. |
| `setPlanStartPosition(Position)` | Plan from this pose. Default: plan from the last waypoint of the adaptive path **constructed** just before this one, if that path is still unfinished at planning time; otherwise from live odometry. This setter overrides both. |
| `setMaxTimeOutMS(ms)` | Gives up and finishes after this, counted from when driving starts. Default 15000 (`PurePursuitConfig.DEFAULT_TIMEOUT_MS`) for the adaptive follower. The legacy `PurePursuitAction` has effectively no timeout (1,000,000,000), so always set one. Autos mostly use 1500 to 5000 (one uses 11000) so a blocked robot doesn't keep pushing. |
| `setFinalSearchRadiusMM(mm)` | Finish radius at the last point (autos mostly use 50; 75 and 100 also appear). |
| `setFinalAngleLockingThresholdDeg(deg)` | Heading tolerance at the end (autos use 5). |
| `setLookAheadRadius(mm)` | Default 150. (Seen with `PurePursuitAction`, unverified for the adaptive follower: legs shorter than about 75 mm finish instantly unless you set 15.) |
| `clearPoints()` | Clears all waypoints. |

**Always call `setPlanStartPosition` in generated code** for any path that:
- starts a section,
- runs after a non-adaptive move (`MoveStraightPIDAction`, `FullFlowerAction`'s push-in), or
- sits inside a branch.

Without it, the path plans from whichever adaptive path was *constructed* just before, which is often in the other branch. If the robot is more than `REPLAN_DISTANCE_MM` (300) from the planned start when the path begins, it throws away both plan starts and replans once from the live position, which costs match time.

Drive limits (`PurePursuitConfig`, for timing a sim): path max velocity 2100 mm/s, max acceleration and deceleration 4500 mm/s², max angular velocity 9.53 rad/s, max wheel velocity 3125 mm/s, lookahead 150 mm, final tolerance 50 mm, final angle tolerance 5°. Drivetrain: wheelbase 232.4 mm, track width 264.0 mm. `getEstimatedPathTimeMS()` returns the planner's own time estimate.

`MoveStraightPIDAction(driveTrain, mm)`: drives straight along the current heading, + = forward, - = backward. `setTimeoutMS(ms)`.

---

## 4. Field (BIOBUZZ, own-alliance frame, mm)

Source: `K/configs/FieldConfig.java`, `K/decode/configs/ShooterConfig.java`, `K/decode/configs/AprilTagConfig.java`.

| Item | Value | Notes |
|---|---|---|
| Field | 3606.8 × 3606.8 | `FIELD_MM`, inside walls |
| Auto midline | x = 1803.4 | Manual G402: own side x < midline during AUTO |
| Hive centre | (1803.4, 1803.4) | |
| Hive frame footprint | x 1175.3–2431.5, y 1308.7–2298.1 | 49.46 × 38.95 in. Nominal, confirm on the field. |
| Hive leg, low-x end | x 1175.3–1326.1, y 1308.7–2298.1 | 2 in tube + 100 mm lean (PLACEHOLDER) |
| Hive leg, high-x end | x 2280.7–2431.5, y 1308.7–2298.1 | |
| Under the Hive | drivable between the legs (along y) | Lowest Cell edge about 777 mm up (code comment citing manual Figure 9-10; unconfirmed) |
| Hive deadzones | 108 mm squares in the 4 inside corners of the legs | Balls there can't be picked up. PLACEHOLDER. |
| Cell A aim point | `TARGET_POINT_1` = (1456.92, 2114.93) | high-y Cell |
| Cell B aim point | `TARGET_POINT_2` = (1456.92, 1504.55) | low-y Cell |
| Target switch | robot y > 1803.4 → Cell A, else Cell B; 150 mm deadband | used by `TurretAutoAlign` / `SharedData.getTargetPoint()` |
| Flower 1 | (1200.15, 30) | on the low-y wall |
| Flower 2 | (63.5, 2400.3) | on the low-x wall |
| Flower 3, 4 | (0, 0) | **PLACEHOLDER**: not measured. Manual: rotate 1/2 by 180° about the centre. |
| Flower footprint | 127 mm square centred on the point | obstacle |
| Garden | `gardenPoint` (220, 3531.8) | ball pile by the high-y wall |
| Pass target | `FieldConfig.passTarget(robot)` | low flat shot under the Hive to the other half |

Start and zero poses (robot centre, facing +x):

| Pose | Value |
|---|---|
| `TwoTipSoloAuto.ROBOT_START_POS` | (787, 3417.5, 0) — against the high-y wall |
| `AprilTagConfig.CORNER_ZERO_POSITION` | (212.72, 188, 0) |
| `FAR_CORNER_ZERO_POSITION` | (3315, 193, 0) |
| `FAR_Y_CORNER_ZERO_POSITION` | (212.72, 3417.5, 0) |
| `TwoTipSoloAuto.PARK_POSITION` | (309.12, 1271.89, 180°) |

Game pieces: POLLEN 2.8 in and NECTAR 3.6 in balls. The footprint code models the ball as 71 mm across. A Hive Cell **tips** once it has been shot enough, after which only the other Cell scores. `SharedData.getHiveUpCell()` holds the current belief (from the Limelight AprilTags under the Cells).

---

## 5. Robot (BIOBUZZ)

Source: `docs/biobuzz-robot-handoff.md` (full hardware notes), `K/navigation/RobotFootprint.java`, `K/decode/configs/TurretConfig.java`.

| Item | Value |
|---|---|
| Footprint | 337 wide × 504 long (front tip 252 and back 252 from centre, intakes included) |
| Drive | 4 mecanum, OctoQuad + 3 goBILDA odometry pods |
| Intakes | **Two**, front (A, `IntakeSide.FRONT`) and back (B, `IntakeSide.BACK`). Each has its own motor and its own pivot servo (lowered = intaking). Held-ball point 212 mm from centre. |
| Capacity | 4 balls shared by both intakes |
| Flower arm | `FlowerMech` servo on the **back** side (`ModuleConfig.FLOWER_SIDE = IntakeSide.BACK`; the older robot handoff doc says A, which is stale). `UP_POS` 0.44, `HOVER_POS` 0.655, `DOWN_POS` 0.69. Intended interlock: the arm is down only while its intake side is down. Today `FlowerMech.lower()` is commented out and autos set the servo directly (`KServoAutoAction` / `FlowerMoveAction`); `IntakeModule.raise()` still lifts the arm first. Driving into a Flower with the arm down knocks its balls into the intake. |
| Stopper | servo holding balls under the shooter. Opening it while feeding shoots. |
| Shooter | 1 × 6000 RPM motor to 6 flywheels, 1:1, keep setpoints ≤ about 70 RPS, hood about 30–40° of travel: all from the team's robot notes, not enforced in code (hood servo end positions are TODO-measure). Speed and hood come from a distance table (`ShooterInterpolationConfig`). |
| Turret | servo, no encoder, pivot 5.6 mm ahead of centre. Limits about ±180° (`MIN/MAX_TURRET_DEG`). It aims at `SharedData.getTargetPoint()` from odometry. |
| Shot | `ShootAllAction` (section 6): shooter at speed, turret aligned and intake at feed speed (all in parallel, each with a timeout) → start the intake → `SHOT_PRE_FEED_MS` 200 later open the stopper → feed for `shootTimeMS` 1400 → close the stopper and stop the intake. Gate timeouts: shooter 1000 by default (`TwoTipSoloAuto` uses 3500), turret 3000, intake 1500. |
| Camera | Limelight 3A on the turret: Hive state (and relocalization, which autos don't use). An Arducam ball camera (`BallVision`) is used by vision pickups. |

---

## 6. Action catalog (what the sim must model)

Packages are relative to `K/`. Times are in ms and distances in mm. This section covers the actions BIOBUZZ autos actually use, in detail. **Section 9 lists every action class in the repo.** "Never done" means the action runs alongside everything else until it is stopped.

**Gotchas**
- `FlowerLower` / `FlowerRaise` no longer exist. To move the arm, use `KServoAutoAction(flowerMech.getServo(), FlowerMech.X_POS)` or `FlowerMoveAction`.
- `FullFlowerAction`'s 8-argument constructor with a `Position flowerExitPosition` **ignores** the exit position. It also does no exit drive and doesn't raise the flower, even though its Javadoc says it does. It also forces both intake sides (`flowerSideOnly=false`). Use the `boolean flowerSideOnly` constructor.
- `ShooterRun` and `TurretAutoAlign` never finish by themselves (only `ShooterStop` marks a `ShooterRun` done) and are **not** children of `ShootAllAction`. The auto adds `shooterRun` to its set once and runs `turretAutoAlign` in the main loop.

### Timing and utility actions
| Class (package) | Constructor | Does / done when |
|---|---|---|
| `WaitAction` (`actions/actionUtilities`) | `(ms)`, `setWaitTimeMS(ms)` | Done after ms from its first tick. |
| `KServoAutoAction` (`actions/actionUtilities`) | `(KServo, pos)`, `(KServo, pos, waitBeforeMS)`, `(KServo, pos, waitBeforeMS, waitAfterMS)` | Waits, then sets the servo. Done after the servo's estimated travel time (no feedback) plus `waitAfterMS`. |
| `SetAutoDelayAction` (`actions/actionUtilities`) | `(opModeUtilities, gamepad1[, defaultMS])`, `getTimeMS()` | Init only: dpad left/right change the delay by ∓500 ms. Done when both bumpers are newly pressed in the same loop. |
| `DecideBranchAction`, `PickBySideAction` (`actions/actionUtilities`), `PickByHiveAction` (`actions/autoActionsPath`) | see section 2.3 | `PickByHiveAction(Cell, whenUp, whenDown)`: on its first tick, picks `whenUp` if `getHiveUpCell()` is null or equals `cell`. It runs the chosen action **itself** (don't add the branches to the parent set) and is done when that action is done. |

### Drive
| Class | Constructor | Does / done when |
|---|---|---|
| `AdaptivePurePursuitAction` (`navigation`) | `(driveTrain)` + section 3 setters | Plans during init. Done when it is at the last point (within radius, angle and speed < 150 mm/s), when the final PID times out (1000), or on `maxTimeOutMS` (default 15000, counted from when driving starts). |
| `PurePursuitAction` (`navigation`) | `(driveTrain)` | Older follower with no planning. Same setters, but its default timeout is effectively infinite (1,000,000,000 ms), so always call `setMaxTimeOutMS`. |
| `MoveStraightPIDAction` (`actions/drivetrain`) | `(driveTrain, mm)`; `setTimeoutMS` (3000), `setMaxPower` (0.7), `setToleranceMM` (10), `setHeadingToleranceDeg` (1), `setFinishOnPass(bool)` | Drives straight along the heading it had at start (+ = forward). Done when within tolerance for 3 loops, when it passes the target (if finish-on-pass is on), or on timeout. |

### Shooter and turret
| Class | Constructor | Does / done when |
|---|---|---|
| `ShooterRun` (`actions/shooter`) | `(opModeUtilities, shooter, Point target, Point launch)` (fixed point), `(…, Point target)` (current pose), `(…, rps, hoodPos)`; `setShooterRunMode(ShooterRunMode)`, `setTargetPoint`, `stop()` | Each tick it sets the flywheel speed and hood from the distance table (distance measured from the turret pivot). **Never done.** Modes: `SHOOT_USING_TARGET_RPS_HOOD`, `SHOOT_USING_DISTANCE`, `SHOOT_USING_FIXED_POINT`, `SHOOT_USING_CURRENT_POINT`, `STOP`. "In range" means within tolerance (0.6–0.75 RPS) for 120 ms. |
| `ShooterStop` (`actions/shooter`) | `(ShooterRun)` or `(Shooter, ShootAllAction)` | Sets shooter power to 0, stops the run, and marks the `ShooterRun` (or the given `ShootAllAction`) done. It is the only thing that finishes a `ShooterRun`. Done in one tick. |
| `ShooterReady` (`actions/shooter`) | `(ShooterRun)`, `setTimeOutMs` | Done when the shooter is in range, or after the timeout (default 1000). |
| `TurretAutoAlign` (`actions/turret`) | `(opModeUtilities, turret[, Point fixedTarget])`, `setTargetPoint`, `stop()` | Each tick it aims the turret from odometry at `SharedData.getTargetPoint()` (or the fixed target). **Never done.** "In range" means within 1.5° and not moving. |
| `TurretReady` (`actions/turret`) | `(TurretAutoAlign)` | Done when aligned, or after 3000. |
| `ShootAllAction` (`actions/shooter`, set) | `(turret, stopper, intake, shooter, shooterRun, turretAutoAlign)` (aims by distance) or `(…, rps, hoodPos)`; `setTargetPoint(TARGET_POINT_1/2)`, `setShooterReadyTimeoutMs`, `setShootTimeMs` (1400) | Applies the target to the shooter and turret, and closes the stopper. Then `shooterReady` ∥ `turretReady` → `intakeRun` feeds at `SHOT_FEED_POWER` (1 = full power, open loop) → wait `SHOT_PRE_FEED_MS` (200) → open stopper → wait `shootTimeMS` (1400) → close stopper and stop the intake. The turret holds still while the stopper is open. Autos fire on timeout. |
| `PushBall` (`actions/shooter/pusher`, set) | `(stopper, intake)` | An alternative feed that the autos don't use. Intake stop, then both sides spin at 0.9 power against the closed stopper for `PRE_FEED_MS` (150) and stay spinning while it opens (`STOPPER_OPEN_MS` 100). Then FRONT and BACK each feed for 1000 ms holding 5 RPS. Then close the stopper. |

### Intake and flower
| Class | Constructor | Does / done when |
|---|---|---|
| `IntakeFullAction` (`actions/intake`, set) | `(stopper, intake, timeMS, power)` (both sides) or `(stopper, intake.getModule(side), timeMS, power)` | Closes the stopper ∥ lowers the side(s) and runs them at `power` for `timeMS`. Autos pass 1,000,000 and stop it with `IntakeStop`. `IntakeConfig.intakePower` = 1. |
| `IntakeStop` (`actions/intake`) | `(Intake)`, `(IntakeRun)`, `(IntakeFullAction)` | Stops the thing it was given (and marks an `IntakeFullAction` done). Done in one tick. |
| `IntakeModuleLower` / `IntakeModuleRaise` (`actions/intake`) | `(intake.getModule(IntakeSide.FRONT/BACK))` | Moves the pivot. Done after `PIVOT_MOVE_MS` (400). Raise lifts the flower arm first if it is down. |
| `FlowerMoveAction` (`actions/intake`) | `(intake, waitBeforeMS, armPos)` | Moves the arm to `armPos` ∥ moves the back pivot to the flower-lift position (0.381) for HOVER/DOWN, or to down (0.30) otherwise. |
| `FullFlowerAction` (`actions/intake`, set) | `(stopper, intake, intakeTimeMS, power, flowerMech, driveTrain, Position flowerIntakePos, boolean flowerSideOnly)`; `getGoToFlower()` returns its path | `goToFlower` (adaptive path via (x, y+100) then `flowerIntakePos`, timeout 5000, radius 75, angle 15°) ∥ intake running (back side only if `flowerSideOnly`). After the path: drive straight −`PUSH_IN_MM` (300, backward, timeout 1000) ∥ arm DOWN → HOVER → DOWN. After the push-in: wait `intakeTimeMS` → stop intake. It ends `PUSH_IN_MM` behind `flowerIntakePos`, with the arm still down. |
| `CheckHiveStateAction` (`actions/cameraVision`) | factories `untilKnown(Cell, ms)`, `untilSettled(Cell[, ms])`, `untilUp(Cell[, ms])`; `.setKnownEndsOnTip(bool)` | Tells vision which Cell to look at (`SharedData.startHiveLook`/`stopHiveLook`). It moves nothing and doesn't write the up-Cell; vision does. It puts `getHiveUpCell()` into its action result. Done conditions: `untilKnown` = a fresh reading (or a tip, if `knownEndsOnTip`); `untilSettled` = a fresh reading and not tipping; `untilUp` = that Cell up and not tipping. All of them also end on timeout (default `AprilTagConfig.HIVE_WAIT_TIMEOUT_MS` 5000). |

Other config the sim may need (`IntakeConfig`): `FEED_GATE_TIMEOUT_MS` 1500, `shootTimeMS` 1400, `PIVOT_MOVE_MS` 400, `FEED_RPS` 5. `ShooterConfig.SHOOTER_READY_TIMEOUT_MS` 1000.

---

## 7. Example: `TwoTipSoloAuto` (trimmed)

`K/biobuzz/TwoTipSoloAuto.java`, Red alliance. This copy is **trimmed**: commented-out code, some comments, unused fields and loop-time logging are removed. Everything kept matches the source, and both branch builders are included in full. The strategy:
- Shoot the preload at Cell A from the start.
- Drive to the garden while intaking on side B.
- **Optionally** (`USE_HIVE_CHECK`) look at whether Cell A tipped, then pick a branch:
  - **notTipped**: shoot the garden balls at Cell A again, then flower 2 → shoot Cell B, then flower 1 → shoot Cell B, then park.
  - **tipped**: cross and shoot Cell B, then flower 1 → shoot Cell B, then flower 2 → shoot Cell B, then park.

Dependency spine of trip 0 and 1 (each row runs once everything in "after" is done; rows with the same "after" run in parallel):

| Action | After |
|---|---|
| `delayBeforeStart` (Wait, driver-picked) | — |
| `shooterRun`, `trip0Shoot`, `intakeModuleRaiseFront`, `intakeModuleLowerBack` | `delayBeforeStart` |
| `trip1GoToGarden` (path), `trip1IntakeFullAction` | `trip0Shoot` |
| `trip1StopIntake` | `trip1GoToGarden` |
| `notTipped` section (or `trip1Look` → `trip1Pick`) | `trip1GoToGarden` (or `trip1Look`) |

A full export starts from this real import block (`TwoTipSoloAuto.java` lines 3–45). Several classes live in surprising packages: `IntakeConfig` is in `actions/intake`, `ShooterConfig` and `ModuleConfig` are in `decode/configs`, `Cell` is nested in `HiveStateDetectionAction`, and `IntakeSide` is in `modules/intake`.

```java
package org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.SetAutoDelayAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.WaitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath.PickByHiveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.CheckHiveStateAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.MoveStraightPIDAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.FullFlowerAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeFullAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleLower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeModuleRaise;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeStop;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.AdaptivePurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.IPurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.PurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.BallVision;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction.Cell;

@Config
@Autonomous(name = "TwoTipSoloAuto", group = "Auto")
public class TwoTipSoloAuto extends KOpMode {
    public static boolean USE_HIVE_CHECK = false;
    public static double LOOK_MS = 2000;
    public static boolean LOOK_ENDS_ON_TIP = false;
    public static double TIPPED_FLOWER2_LOWER_MS = 1500;
    public static double TIPPED_CROSS_TIMEOUT_MS = 5000;

    KActionSet redThreeTipSoloAuto;
    public DriveTrain driveTrain;
    Shooter shooter; Intake intake; Stopper stopper; Turret turret; FlowerMech flowerMech;
    TurretAutoAlign turretAutoAlign; BallVision ballVision;
    ShooterRun shooterRun; // shared by every shot

    final double flower1IntakeMS = 1000;
    final double flower2IntakeMS = 800;
    static final boolean FLOWER_SIDE_ONLY = true;
    public static final Position ROBOT_START_POS = new Position(787, 3417.5, Math.toRadians(0));
    final static Position PARK_POSITION = new Position(309.12, 1271.89, Math.toRadians(180));
    final double AUTO_LENGTH_MS = 30000;
    static final boolean USE_LIMELIGHT = true;
    final double FORCE_PARK_MS_LEFT = 2700;

    static final private double FLOWER_INTAKE_OFFSET_MM = 400;
    static final private double FLOWER_EXIT_OFFSET_MM = 400;
    // Correction hack: the flower spots were tuned against an older, wrong start pose.
    static final private double START_SHIFT_X_MM = 787 - 777.88;
    static final private double START_SHIFT_Y_MM = 3417.5 - 3245.61;
    static public final Position FLOWER_INTAKE_POSITION_1 = new Position(FieldConfig.FLOWER_1_POINT.getX() + START_SHIFT_X_MM, FieldConfig.FLOWER_1_POINT.getY() + FLOWER_INTAKE_OFFSET_MM + START_SHIFT_Y_MM - 75, Math.toRadians(90));
    static public final Position FLOWER_INTAKE_POSITION_2 = new Position(FieldConfig.FLOWER_2_POINT.getX() + FLOWER_INTAKE_OFFSET_MM + START_SHIFT_X_MM, FieldConfig.FLOWER_2_POINT.getY() - 200 + START_SHIFT_Y_MM, Math.toRadians(0));

    static final Position GARDEN_POS = new Position(259.12, 3401.89, Math.toRadians(0));
    static final Position B_SHOOT_POS = new Position(722.72, 321.89, Math.toRadians(90));
    static final Position FLOWER_1_END = new Position(FLOWER_INTAKE_POSITION_1.getX(),
            FLOWER_INTAKE_POSITION_1.getY() - FullFlowerAction.PUSH_IN_MM, Math.toRadians(90));
    static final Position FLOWER_2_END = new Position(FLOWER_INTAKE_POSITION_2.getX() - FullFlowerAction.PUSH_IN_MM,
            FLOWER_INTAKE_POSITION_2.getY(), Math.toRadians(0));

    @Override
    protected void initializeRobotConfig() {
        super.initializeRobotConfig();
        this.allianceColor = AllianceColor.RED;
        SharedData.setAllianceColor(allianceColor);
    }

    @Override
    protected void initializeRobot() {
        super.initializeRobot();
        DriveTrain.setInstanceNull();
        driveTrain = DriveTrain.getInstance(opModeUtilities);
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        sleep(1000);
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, ROBOT_START_POS);
        redThreeTipSoloAuto = new KActionSet();
        redThreeTipSoloAuto.setName("redThreeTipSoloAuto");
        intake = new Intake(opModeUtilities);
        flowerMech = intake.getFlower();
        shooter = new Shooter(opModeUtilities);
        stopper = new Stopper(opModeUtilities);
        Turret.setInstanceNull();
        turret = Turret.getInstance(opModeUtilities);
        turretAutoAlign = new TurretAutoAlign(opModeUtilities, turret);
        SharedData.resetHiveState(Cell.A);            // statics outlive an OpMode
        if (USE_LIMELIGHT) startAprilTagDetection(turret);
        flowerMech.getServo().setPosition(FlowerMech.UP_POS);
        SharedData.resetBallInformation();
        ballVision = BallVision.start(hardwareMap, BallVision.Detector.TFLITE, false);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();

        // ---------- TRIP 0: preload at Cell A ----------
        WaitAction delayBeforeStart = new WaitAction(0);   // set from SetAutoDelayAction below
        delayBeforeStart.setName("delayBeforeStart");
        redThreeTipSoloAuto.addAction(delayBeforeStart);

        shooterRun = new ShooterRun(opModeUtilities, shooter, ShooterConfig.TARGET_POINT_1, ROBOT_START_POS.toPoint());
        shooterRun.setShooterRunMode(ShooterRunMode.STOP);
        shooterRun.setName("shooterRun");
        shooterRun.setDependentActions(delayBeforeStart);
        redThreeTipSoloAuto.addAction(shooterRun);

        ShootAllAction trip0Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        trip0Shoot.setName("trip0Shoot");
        trip0Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_1); // Cell A
        trip0Shoot.setDependentActions(delayBeforeStart);
        trip0Shoot.setShooterReadyTimeoutMs(3500);
        redThreeTipSoloAuto.addAction(trip0Shoot);

        IntakeModuleRaise intakeModuleRaiseFront = new IntakeModuleRaise(intake.getModule(IntakeSide.FRONT));
        intakeModuleRaiseFront.setName("intakeModuleRaiseFront");
        intakeModuleRaiseFront.setDependentActions(delayBeforeStart);
        redThreeTipSoloAuto.addAction(intakeModuleRaiseFront);

        IntakeModuleLower intakeModuleLowerBack = new IntakeModuleLower(intake.getModule(IntakeSide.BACK));
        intakeModuleLowerBack.setName("intakeModuleLowerBack");
        intakeModuleLowerBack.setDependentActions(delayBeforeStart);
        redThreeTipSoloAuto.addAction(intakeModuleLowerBack);

        // ---------- TRIP 1: garden, intake on side B ----------
        IPurePursuitAction trip1GoToGarden = new AdaptivePurePursuitAction(driveTrain);
        trip1GoToGarden.setMaxTimeOutMS(1500);
        trip1GoToGarden.setName("trip3GoToGarden");      // (sic: should match the variable)
        trip1GoToGarden.addPosition(GARDEN_POS);
        trip1GoToGarden.setFinalSearchRadiusMM(50);
        trip1GoToGarden.setFinalAngleLockingThresholdDeg(5);
        trip1GoToGarden.setDependentActions(trip0Shoot);
        redThreeTipSoloAuto.addAction(trip1GoToGarden);

        IntakeFullAction trip1IntakeFullAction = new IntakeFullAction(stopper, intake.getModule(IntakeSide.BACK), 1_000_000, IntakeConfig.intakePower);
        trip1IntakeFullAction.setName("trip3IntakeFullAction");
        trip1IntakeFullAction.setDependentActions(trip0Shoot);
        redThreeTipSoloAuto.addAction(trip1IntakeFullAction);

        IntakeStop trip1StopIntake = new IntakeStop(trip1IntakeFullAction);
        trip1StopIntake.setName("trip3StopIntake");
        trip1StopIntake.setDependentActions(trip1GoToGarden);
        redThreeTipSoloAuto.addAction(trip1StopIntake);

        // ---------- Hive check and branch ----------
        if (USE_HIVE_CHECK) {
            CheckHiveStateAction trip1Look = CheckHiveStateAction.untilKnown(Cell.A, LOOK_MS).setKnownEndsOnTip(LOOK_ENDS_ON_TIP);
            trip1Look.setName("trip1Look");
            trip1Look.setDependentActions(trip1GoToGarden);
            redThreeTipSoloAuto.addAction(trip1Look);

            PickByHiveAction trip1Pick = new PickByHiveAction(Cell.A, buildNotTippedBranch(), buildTippedBranch());
            trip1Pick.setName("trip1Pick");
            trip1Pick.setDependentActions(trip1Look);
            redThreeTipSoloAuto.addAction(trip1Pick);
        } else {
            KActionSet notTipped = buildNotTippedBranch();
            notTipped.setDependentActions(trip1GoToGarden);
            redThreeTipSoloAuto.addAction(notTipped);
        }

        // ---------- force park (run by the main loop, not the set) ----------
        IPurePursuitAction forcePark = new AdaptivePurePursuitAction(driveTrain);
        forcePark.setMaxTimeOutMS(3000);
        forcePark.setName("forcePark");
        forcePark.addPosition(PARK_POSITION);

        // ---------- init loop: pick delay while paths plan ----------
        SetAutoDelayAction setAutoDelayAction = new SetAutoDelayAction(opModeUtilities, gamepad1);
        setAutoDelayAction.setName("setAutoDelayAction");
        while (!setAutoDelayAction.getIsDone() && opModeInInit()) {
            AdaptivePurePursuitAction.runPrecomputeStepForAll();
            telemetry.addLine(AdaptivePurePursuitAction.precomputeStatus());
            addGoalStateTelemetry();
            addOdometryTelemetry();
            setAutoDelayAction.updateCheckDone();
            initLoop();
        }
        delayBeforeStart.setWaitTimeMS(setAutoDelayAction.getTimeMS());

        waitForStartPrecomputingPaths();
        ElapsedTime matchTimer = new ElapsedTime();
        boolean forceParking = false;

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            intake.update();
            turretAutoAlign.updateCheckDone();

            if (matchTimer.milliseconds() >= AUTO_LENGTH_MS - FORCE_PARK_MS_LEFT && !forceParking) {
                forceParking = true;
                stopEverythingButDrive();
            }
            if (forceParking) forcePark.updateCheckDone();
            else redThreeTipSoloAuto.updateCheckDone();
            addGoalStateTelemetry();
            telemetry.update();
        }
        shooter.stop();
        ballVision.close();
        cleanupRobot();
    }

    /** Cell A still up: garden balls at Cell A again, flower 2 -> Cell B, flower 1 -> Cell B, park. */
    private KActionSet buildNotTippedBranch() {
        KActionSet notTipped = new KActionSet();
        notTipped.setName("notTipped");

        ShootAllAction ntGardenShoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        ntGardenShoot.setName("ntGardenShoot");
        ntGardenShoot.setTargetPoint(ShooterConfig.TARGET_POINT_1);
        notTipped.addAction(ntGardenShoot);

        // --- flower 2, then Cell B ---
        WaitAction nt2WaitBeforeLower = new WaitAction(1000);
        nt2WaitBeforeLower.setName("nt2WaitBeforeLower");
        nt2WaitBeforeLower.setDependentActions(ntGardenShoot);
        notTipped.addAction(nt2WaitBeforeLower);

        KServoAutoAction nt2FlowerLower = new KServoAutoAction(flowerMech.getServo(), FlowerMech.HOVER_POS);
        nt2FlowerLower.setName("nt2FlowerLower");
        nt2FlowerLower.setDependentActions(nt2WaitBeforeLower);
        notTipped.addAction(nt2FlowerLower);

        FullFlowerAction nt2Flower2Intake = new FullFlowerAction(stopper, intake, flower2IntakeMS, IntakeConfig.intakePower, flowerMech,
                driveTrain, FLOWER_INTAKE_POSITION_2, FLOWER_SIDE_ONLY);
        nt2Flower2Intake.setName("nt2Flower2Intake");
        nt2Flower2Intake.getGoToFlower().setPlanStartPosition(GARDEN_POS);
        nt2Flower2Intake.setDependentActions(ntGardenShoot);
        notTipped.addAction(nt2Flower2Intake);

        IntakeFullAction nt2IntakeFullAction = new IntakeFullAction(stopper, intake.getModule(ModuleConfig.FLOWER_SIDE), 1000, IntakeConfig.intakePower);
        nt2IntakeFullAction.setName("nt2IntakeFullAction");
        nt2IntakeFullAction.setDependentActions(nt2Flower2Intake);
        notTipped.addAction(nt2IntakeFullAction);

        WaitAction nt2WaitBeforeRaise = new WaitAction(1200);
        nt2WaitBeforeRaise.setName("nt2WaitBeforeRaise");
        nt2WaitBeforeRaise.setDependentActions(nt2Flower2Intake);
        notTipped.addAction(nt2WaitBeforeRaise);

        KServoAutoAction nt2FlowerRaise = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        nt2FlowerRaise.setName("nt2FlowerRaise");
        nt2FlowerRaise.setDependentActions(nt2WaitBeforeRaise);
        notTipped.addAction(nt2FlowerRaise);

        MoveStraightPIDAction nt2Flower2BackUp = new MoveStraightPIDAction(driveTrain, 180);
        nt2Flower2BackUp.setTimeoutMS(350);
        nt2Flower2BackUp.setName("nt2Flower2BackUp");
        nt2Flower2BackUp.setDependentActions(nt2Flower2Intake);
        notTipped.addAction(nt2Flower2BackUp);

        WaitAction waitForAlliance = new WaitAction(4000);
        waitForAlliance.setName("waitForAlliance");
        waitForAlliance.setDependentActions(nt2Flower2BackUp);
        notTipped.addAction(waitForAlliance);

        IPurePursuitAction nt2GoToShoot = new AdaptivePurePursuitAction(driveTrain);
        nt2GoToShoot.setName("nt2GoToShoot");
        nt2GoToShoot.setMaxTimeOutMS(4000);
        nt2GoToShoot.setPlanStartPosition(FLOWER_2_END);
        nt2GoToShoot.addPosition(559.12, 1771.89, 105);
        nt2GoToShoot.addPosition(809.12, 596.89, 105);
        nt2GoToShoot.addPosition(B_SHOOT_POS);
        nt2GoToShoot.setFinalSearchRadiusMM(50);
        nt2GoToShoot.setFinalAngleLockingThresholdDeg(5);
        nt2GoToShoot.setDependentActions(nt2Flower2BackUp, waitForAlliance);
        notTipped.addAction(nt2GoToShoot);

        ShootAllAction nt2Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        nt2Shoot.setName("nt2Shoot");
        nt2Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_2); // Cell B
        nt2Shoot.setDependentActions(nt2GoToShoot);
        notTipped.addAction(nt2Shoot);

        // --- flower 1, Cell B in place ---
        WaitAction nt3WaitBeforeLower = new WaitAction(200);
        nt3WaitBeforeLower.setName("nt3WaitBeforeLower");
        nt3WaitBeforeLower.setDependentActions(nt2Shoot);
        notTipped.addAction(nt3WaitBeforeLower);

        KServoAutoAction nt3FlowerLower = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        nt3FlowerLower.setName("nt3FlowerLower");
        nt3FlowerLower.setDependentActions(nt3WaitBeforeLower);
        notTipped.addAction(nt3FlowerLower);

        FullFlowerAction nt3Flower1Intake = new FullFlowerAction(stopper, intake, flower1IntakeMS, IntakeConfig.intakePower, flowerMech,
                driveTrain, FLOWER_INTAKE_POSITION_1, FLOWER_SIDE_ONLY);
        nt3Flower1Intake.setName("nt3Flower1Intake");
        nt3Flower1Intake.getGoToFlower().setPlanStartPosition(B_SHOOT_POS);
        nt3Flower1Intake.setDependentActions(nt2Shoot);
        notTipped.addAction(nt3Flower1Intake);

        ShootAllAction nt3Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        nt3Shoot.setName("nt3Shoot");
        nt3Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_2);
        nt3Shoot.setDependentActions(nt3Flower1Intake);
        notTipped.addAction(nt3Shoot);

        WaitAction nt3WaitBeforeRaise = new WaitAction(1200);
        nt3WaitBeforeRaise.setName("nt3WaitBeforeRaise");
        nt3WaitBeforeRaise.setDependentActions(nt3Shoot);
        notTipped.addAction(nt3WaitBeforeRaise);

        KServoAutoAction nt3FlowerRaise = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        nt3FlowerRaise.setName("nt3FlowerRaise");
        nt3FlowerRaise.setDependentActions(nt3WaitBeforeRaise);
        notTipped.addAction(nt3FlowerRaise);

        // --- park ---
        IPurePursuitAction ntPark = new AdaptivePurePursuitAction(driveTrain);
        ntPark.setName("ntPark");
        ntPark.setMaxTimeOutMS(3000);
        ntPark.setPlanStartPosition(FLOWER_1_END);
        ntPark.addPosition(809.12, 1036.89, 180);
        ntPark.addPosition(PARK_POSITION);
        ntPark.setFinalSearchRadiusMM(50);
        ntPark.setFinalAngleLockingThresholdDeg(5);
        ntPark.setDependentActions(nt3Shoot);
        notTipped.addAction(ntPark);

        return notTipped;
    }

    /**
     * Cell A tipped: cross to the B spot with the garden balls -> Cell B, flower 1 -> Cell B in place, flower 2 ->
     * back to the B spot -> Cell B, park. Flower 1 goes first because the robot is already on the B side.
     */
    private KActionSet buildTippedBranch() {
        KActionSet tipped = new KActionSet();
        tipped.setName("tipped");

        IPurePursuitAction t1Cross = new PurePursuitAction(driveTrain);
        t1Cross.setName("t1Cross");
        t1Cross.setMaxTimeOutMS(TIPPED_CROSS_TIMEOUT_MS); // give up if blocked, so the robot never keeps pushing
        t1Cross.setPlanStartPosition(GARDEN_POS);
        t1Cross.addPosition(609.12, 1871.89, 100);
        t1Cross.addPosition(873.12, 571.89, 100);
        t1Cross.setFinalSearchRadiusMM(50);
        t1Cross.setFinalAngleLockingThresholdDeg(5);
        tipped.addAction(t1Cross);

        ShootAllAction t1Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        t1Shoot.setName("t1Shoot");
        t1Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_2); // Cell B
        t1Shoot.setDependentActions(t1Cross);
        tipped.addAction(t1Shoot);

        WaitAction t2WaitBeforeLower = new WaitAction(200);
        t2WaitBeforeLower.setName("t2WaitBeforeLower");
        t2WaitBeforeLower.setDependentActions(t1Shoot);
        tipped.addAction(t2WaitBeforeLower);

        KServoAutoAction t2FlowerLower = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        t2FlowerLower.setName("t2FlowerLower");
        t2FlowerLower.setDependentActions(t2WaitBeforeLower);
        tipped.addAction(t2FlowerLower);

        FullFlowerAction t2Flower1Intake = new FullFlowerAction(stopper, intake, flower1IntakeMS, IntakeConfig.intakePower, flowerMech,
                driveTrain, FLOWER_INTAKE_POSITION_1, FLOWER_SIDE_ONLY);
        t2Flower1Intake.setName("t2Flower1Intake");
        t2Flower1Intake.getGoToFlower().setPlanStartPosition(B_SHOOT_POS);
        t2Flower1Intake.setDependentActions(t1Shoot);
        tipped.addAction(t2Flower1Intake);

        ShootAllAction t2Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        t2Shoot.setName("t2Shoot");
        t2Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_2); // Cell B
        t2Shoot.setDependentActions(t2Flower1Intake);
        tipped.addAction(t2Shoot);

        KServoAutoAction t3ArmUp = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        t3ArmUp.setName("t3ArmUp");
        t3ArmUp.setDependentActions(t2Shoot);
        tipped.addAction(t3ArmUp);

        WaitAction t3WaitBeforeLower = new WaitAction(TIPPED_FLOWER2_LOWER_MS);
        t3WaitBeforeLower.setName("t3WaitBeforeLower");
        t3WaitBeforeLower.setDependentActions(t3ArmUp);
        tipped.addAction(t3WaitBeforeLower);

        KServoAutoAction t3FlowerLower = new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS);
        t3FlowerLower.setName("t3FlowerLower");
        t3FlowerLower.setDependentActions(t3WaitBeforeLower);
        tipped.addAction(t3FlowerLower);

        FullFlowerAction t3Flower2Intake = new FullFlowerAction(stopper, intake, flower2IntakeMS, IntakeConfig.intakePower, flowerMech,
                driveTrain, FLOWER_INTAKE_POSITION_2, FLOWER_SIDE_ONLY);
        t3Flower2Intake.setName("t3Flower2Intake");
        t3Flower2Intake.getGoToFlower().setPlanStartPosition(FLOWER_1_END);
        t3Flower2Intake.getGoToFlower().clearPoints();
        t3Flower2Intake.getGoToFlower().addPosition(609.12, 1071.89, Math.toRadians(0));
        t3Flower2Intake.getGoToFlower().addPosition(FLOWER_INTAKE_POSITION_2);
        t3Flower2Intake.setDependentActions(t2Shoot);
        tipped.addAction(t3Flower2Intake);

        IntakeFullAction t3IntakeFullAction = FLOWER_SIDE_ONLY
                ? new IntakeFullAction(stopper, intake.getModule(ModuleConfig.FLOWER_SIDE), 2500, IntakeConfig.intakePower)
                : new IntakeFullAction(stopper, intake, 2500, IntakeConfig.intakePower);
        t3IntakeFullAction.setName("t3IntakeFullAction");
        t3IntakeFullAction.setDependentActions(t3Flower2Intake);
        tipped.addAction(t3IntakeFullAction);

        WaitAction t3WaitBeforeRaise = new WaitAction(1000);
        t3WaitBeforeRaise.setName("t3WaitBeforeRaise");
        t3WaitBeforeRaise.setDependentActions(t3Flower2Intake);
        tipped.addAction(t3WaitBeforeRaise);

        KServoAutoAction t3FlowerRaise = new KServoAutoAction(flowerMech.getServo(), FlowerMech.UP_POS);
        t3FlowerRaise.setName("t3FlowerRaise");
        t3FlowerRaise.setDependentActions(t3WaitBeforeRaise);
        tipped.addAction(t3FlowerRaise);

        IPurePursuitAction t3GoToShoot = new AdaptivePurePursuitAction(driveTrain);
        t3GoToShoot.setName("t3GoToShoot");
        t3GoToShoot.setMaxTimeOutMS(4001); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        t3GoToShoot.setPlanStartPosition(FLOWER_2_END);
        t3GoToShoot.addPosition(457.12, 1806.89, 90);
        t3GoToShoot.addPosition(872.72, 671.89, 90);
        t3GoToShoot.addPosition(872.72, 471.89, 90);
        t3GoToShoot.addPosition(B_SHOOT_POS);
        t3GoToShoot.setFinalSearchRadiusMM(50);
        t3GoToShoot.setFinalAngleLockingThresholdDeg(5);
        t3GoToShoot.setDependentActions(t3Flower2Intake);
        tipped.addAction(t3GoToShoot);

        ShootAllAction t3Shoot = new ShootAllAction(turret, stopper, intake, shooter, shooterRun, turretAutoAlign);
        t3Shoot.setName("t3Shoot");
        t3Shoot.setTargetPoint(ShooterConfig.TARGET_POINT_2); // Cell B
        t3Shoot.setDependentActions(t3GoToShoot);
        tipped.addAction(t3Shoot);

        IPurePursuitAction tPark = new AdaptivePurePursuitAction(driveTrain);
        tPark.setName("tPark");
        tPark.setMaxTimeOutMS(3000); // give up if blocked, so the robot never keeps pushing (TODO-measure)
        tPark.setPlanStartPosition(B_SHOOT_POS);
        tPark.addPosition(909.12, 1136.89, 180);
        tPark.addPosition(PARK_POSITION);
        tPark.setFinalSearchRadiusMM(50);
        tPark.setFinalAngleLockingThresholdDeg(5);
        tPark.setDependentActions(t3Shoot);
        tipped.addAction(tPark);

        return tipped;
    }

    @Override
    protected void initLoop() { turretAutoAlign.updateCheckDone(); }  // aim during init

    private void stopEverythingButDrive() {
        shooter.stop();
        intake.stop();
        turretAutoAlign.stop();
        SharedData.stopHiveLook();
    }
}
```

Other autos in `K/biobuzz/` worth reading as patterns: `AdaptiveHiveSoloAuto` (WIP; flower branches with `DecideBranchAction`), `TwoTipSoloGardenSplit`, `ShootSecondCheckAuto`, `ThreeTipAllianceAuto`, `ShootParkOnlyAuto` (the minimal one). Last season's (DECODE) autos in `K/decode/auto/` are `@Disabled` and use a different robot.

---

## 8. Export contract (what the simulator should generate)

### 8.1 Section export = a builder method
Same shape as `buildNotTippedBranch()`:

```java
/** <one-line description of the section> */
private KActionSet build<SectionName>() {
    KActionSet <section> = new KActionSet();
    <section>.setName("<section>");
    // per action, always these lines, in this order:
    <Type> <name> = new <Type>(<args>);
    <name>.setName("<name>");                 // unique, equal to the variable name
    <name>.setDependentActions(<deps...>);    // omit only for the section's entry actions
    <section>.addAction(<name>);
    ...
    return <section>;
}
```

Called from `runOpMode()` like this:
```java
KActionSet <section> = build<SectionName>();
<section>.setDependentActions(<previous step>);
auto.addAction(<section>);
```

- **In-scope fields** a section may use: `driveTrain, shooter, intake, stopper, turret, flowerMech, shooterRun, turretAutoAlign, opModeUtilities`, plus static config (`ShooterConfig.TARGET_POINT_1/2`, `IntakeConfig.intakePower`, `FlowerMech.*_POS`, `ModuleConfig.FLOWER_SIDE`, `IntakeSide.FRONT/BACK`, `FieldConfig.*`) and named `Position` constants in the OpMode.
- **Entry actions** of a section have no dependencies inside the section; the section's own `setDependentActions` gates them.
- **Every path inside a section calls `setPlanStartPosition(<pose where the robot will be>)`**, including paths inside `FullFlowerAction` (`getGoToFlower().setPlanStartPosition(...)`). Without it, a path plans from the wrong place (section 3).
- Emit named poses as `static final Position NAME = new Position(x, y, Math.toRadians(deg));` and waypoints as `addPosition(x, y, deg)`.
- Every drive gets a `setMaxTimeOutMS`, so a blocked robot never keeps pushing.
- **Never-done actions must stay at the top level.** `ShooterRun` and `TurretAutoAlign` never finish on their own (only a `ShooterStop` marks a `ShooterRun` done), so never put them inside a `buildX()` section and never make anything depend on them. A set only finishes when every child is done, so the section and everything after it would wait forever.
- **Every `IntakeFullAction` with the run-until-stopped time (1,000,000) needs a matching `IntakeStop` in the same section.** `FullFlowerAction` stops its own intake.
- **Branches.** The two styles are wired in opposite ways:
  - `PickByHiveAction` / `PickBySideAction` run the chosen branch **inside themselves**. Do **not** `addAction` the branches to the parent set; if you do, a branch with no dependencies starts at t=0.
  - `DecideBranchAction`: you **must** `addAction` both branches to the same set, each with `setDependentActions(decide)`, and make `decide` depend on the check that produces its answer.
- Imports: add one for every class used. Copy the block in section 7 and add to it (every action class and its package is in section 9).

### 8.2 Full export = a whole OpMode
Copy the section 7 skeleton exactly: `@Config @Autonomous(name, group="Auto")`, `extends KOpMode`, `initializeRobotConfig` with alliance, `initializeRobot` with the start pose, `WaitAction delayBeforeStart` first, the sections, `forcePark`, the init loop with `runPrecomputeStepForAll()` and `SetAutoDelayAction`, `waitForStartPrecomputingPaths()`, and the main loop (`intake.update()`, `turretAutoAlign.updateCheckDone()`, force park at 30000 − `FORCE_PARK_MS_LEFT`), then cleanup. The file name must equal the class name and should live in `K/biobuzz/`.

### 8.3 Things a sim should flag
- Path segments that cross a Hive leg, a flower footprint, or the walls (with the 337 × 504 footprint swept along the path).
- Crossing the auto midline (x > 1803.4) during AUTO (G402).
- More than 4 balls held. Shooting with 0 balls.
- A path whose real start differs from its planned start by more than 300 mm (it would replan live).
- The flower arm down while the back (flower-side) intake is raised (`raise()` will lift the arm).
- The total time going past 27.3 s (30 s − force park), and anything still running at force park.
- Duplicate or mismatched `setName` values.
- `ShooterRun` / `TurretAutoAlign` inside a section, or used as a dependency. An `IntakeFullAction(…, 1_000_000, …)` without an `IntakeStop`.

---

## 9. Every action class in the repo

This lists **every** class under `K/` that inherits from `Action` (directly or indirectly): 62 classes, generated from the source on 2026-12-20. It shows exactly what the exporter can emit. Don't emit a class that isn't on this list, and use only the constructors shown. Things to know:
- **Packages:** the package is `org.firstinspires.ftc.teamcode.kalipsorobotics.` + the bold path, with `/` replaced by `.`. Example: `actions/intake` → `import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeStop;`.
- **Usage column:** how many of the 9 BIOBUZZ autos in `K/biobuzz/` construct the class (`new X(`) or call one of its static methods. 0/9 means nobody uses it in a BIOBUZZ auto yet. It exists and compiles, but it's untried in auto.
- **What to emit:** for exported autos, prefer the classes the BIOBUZZ autos already use (detailed in section 6).
  - `actions/autoActions/pathActions/decode` is **last season's (DECODE) robot**. Don't emit it.
  - TeleOp-only classes are marked. `DriveAction` and `FieldOrientedDriveAction` are TeleOp drive controllers (they implement `DriveController`, not `Action`), so they don't appear.
- **Not actions:** module methods (`intake.stop()`, `shooter.stop()`, `flowerMech.getServo().setPosition(...)`) aren't actions. They only appear in OpMode init and cleanup code.
- **One-off conditions:** BIOBUZZ autos sometimes write an anonymous subclass, e.g. `new WaitAction(ms) { @Override protected void update() { ... } }` in `ShootSecondCheckAuto`. An exporter can emit that for custom gates, but prefer a listed class.

**`actions`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `RunUntilStallAction` | `Action` | (DcMotor motor, double power, double maxTimeoutMS) | Runs a raw DcMotor at a power until it stalls or maxTimeoutMS passes, then holds 0.2 power with brake. | 0/9 |

**`actions/actionUtilities`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `DecideBranchAction` | `Action` | (BooleanSupplier predicate, Action matchAction, Action noMatchAction) | When it runs, asks predicate once and disables the branch that was not chosen: noMatchAction if predicate is true, matchAction if it is false. | 1/9 |
| `DoneStateAction` | `Action` | () | Already done. Used as a no-op dependency (WaitAction, TurretAutoAlign and AdaptivePurePursuitAction add one). | 0/9 |
| `KActionSet` | `Action` | `()` (default) | Container: runs its children by their dependencies, done when every non-disabled child is done (section 2.2). | 9/9 |
| `KCRServoAutoAction` | `Action` | (KCRServo kCRServo, double power) | Sets a continuous-rotation servo power, done at once. | 0/9 |
| `KServoAutoAction` | `Action` | (KServo kServo, double targetPos) <br> (KServo kServo, double targetPos, double waitBeforeMoveMS) <br> (KServo kServo, double targetPos, double waitBeforeMoveMS, double waitAfterMoveMS) | Moves a servo to a 0..1 position, done after its estimated travel time (plus optional waits). | 7/9 |
| `PickBySideAction` | `Action` | (Action whenLowY, Action whenHighY) | Runs one of two actions, picked when it starts by which end of the Hive the robot is on (y vs the field center). | 1/9 |
| `SetAutoDelayAction` | `Action` | (OpModeUtilities opModeUtilities, Gamepad gamepad) <br> (OpModeUtilities opModeUtilities, Gamepad gamepad, int defaultDelayMS) | Init-time start-delay picker on the gamepad (dpad ±500 ms, both bumpers to finish). | 9/9 |
| `WaitAction` | `Action` | (double targetWaitTimeMS) | Done after a fixed number of ms from its first tick. | 9/9 |

**`actions/autoActions/pathActions/decode`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `DepotRoundTrip` | `KActionSet` | (OpModeUtilities opModeUtilities, DriveTrain drivetrain, TurretAutoAlign turretAutoAlign, Shooter shooter, Stopper stopper, Intake intake, Point target, Point launchPos, double waitForShooterReadyMS, AllianceColor allianceColor, boolean useAdaptivePP) <br> (OpModeUtilities opModeUtilities, DriveTrain drivetrain, TurretAutoAlign turretAutoAlign, Shooter shooter, Stopper stopper, Intake intake, Point target, Point launchPos, double waitForShooterReadyMS, AllianceColor allianceColor) | DECODE (last season) trip set: drive to the depot, intake, drive back, shoot. Legacy, not for BIOBUZZ autos. | 0/9 |
| `RampCycleAction` | `KActionSet` | (OpModeUtilities opModeUtilities, DriveTrain driveTrain, TurretAutoAlign turretAutoAlign, Shooter shooter, Stopper stopper, Intake intake, Point targetPoint, Point launchPos, double waitForShooterReadyMS, double waitTimeAfterMoveToEat, double waitForGate) <br> (OpModeUtilities opModeUtilities, DriveTrain driveTrain, TurretAutoAlign turretAutoAlign, Shooter shooter, Stopper stopper, Intake intake, Point targetPoint, Point launchPos, double waitForShooterReadyMS) <br> (OpModeUtilities opModeUtilities, DriveTrain driveTrain, TurretAutoAlign turretAutoAlign, Shooter shooter, Stopper stopper, Intake intake, Point targetPoint, Point launchPos, double waitForShooterReadyMS, double waitTimeAfterMoveToEat) | DECODE (last season) ramp cycle: drive to ramp, intake, drive to launch, shoot. Legacy. | 0/9 |
| `RoundTripAction` | `KActionSet` | (OpModeUtilities opModeUtilities, DriveTrain drivetrain, TurretAutoAlign turretAutoAlign, Shooter shooter, Stopper stopper, Intake intake, Point targetPoint, Point launchPoint, double waitForShooterReadyMS, boolean shouldRunIntake, boolean shouldDependOnFlywheel, boolean useAdaptivePP) <br> (OpModeUtilities opModeUtilities, DriveTrain drivetrain, TurretAutoAlign turretAutoAlign, Shooter shooter, Stopper stopper, Intake intake, Point targetPoint, Point launchPos, double waitForShooterReadyMS) <br> (OpModeUtilities opModeUtilities, DriveTrain drivetrain, TurretAutoAlign turretAutoAlign, Shooter shooter, Stopper stopper, Intake intake, Point targetPoint, Point launchPos, double waitForShooterReadyMS, boolean shouldDependOnFlywheel) <br> (OpModeUtilities opModeUtilities, DriveTrain drivetrain, TurretAutoAlign turretAutoAlign, Shooter shooter, Stopper stopper, Intake intake, Point targetPoint, Point launchPoint, double waitForShooterReadyMS, boolean shouldRunIntake, boolean shouldDependOnFlywheel) | DECODE (last season) trip set: drive through balls with the intake (PurePursuitReady gates), shoot via ShooterRun/ShooterReady/TurretReady/PushBall. Legacy, but shows the composite-trip pattern. | 0/9 |
| `VisionRoundTripAction` | `RoundTripAction` | none public | DECODE (last season) RoundTripAction with a vision lookout. Legacy. | 0/9 |

**`actions/autoActionsPath`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `AutoToBallsPathingAction` | `Action` | (DriveTrain driveTrain, Stopper stopper, Intake intake, boolean auto) <br> (DriveTrain driveTrain, Stopper stopper, Intake intake, Point target, boolean auto) <br> (DriveTrain driveTrain, Stopper stopper, Intake intake, Point target, boolean auto, Point flower) | Drives the robot to a ball (or the middle of a cluster of balls) and stops facing it, so the intake can pick it up. | 0/9 |
| `DecisionRoundTripAction` | `KActionSet` | (OpModeUtilities opModeUtilities, DriveTrain driveTrain, Shooter shooter, Stopper stopper, Intake intake, FlowerMech flowerMech, TurretAutoAlign turretAutoAlign, ShootDecisionAction shootDecision, IntakeDecisionAction decision, double flowerIntakeMS) | One trip, written like a trip in RedThreeTipSoloAuto: intake (where IntakeDecisionAction says) -> go to shoot -> shoot -> stop shooter. | 1/9 |
| `PickByHiveAction` | `Action` | (Cell cell, Action whenUp, Action whenDown) | Runs one of two actions, picked when it starts by SharedData.getHiveUpCell() (pattern: PickBySideAction). | 2/9 |
| `VisionPickupAction` | `Action` | (DriveTrain driveTrain, Stopper stopper, Intake intake, AllianceColor allianceColor) | V1 vision pickup, one trip: look once, pick the best pile, and drive straight through it with the intake running the whole way. | 0/9 |

**`actions/beambreak`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `BeamBreakCountAction` | `Action` | (OpModeUtilities opModeUtilities) <br> (BeamBreakArray array) | Polls the beam break sensors and publishes the ball count to SharedData. (TeleOp (beam breaks not on robot yet)) | 0/9 |
| `WaitForBallCountAction` | `Action` | (BeamBreakArray array, Comparison comparison, int targetCount) <br> (BeamBreakArray array, Comparison comparison, int targetCount, double timeoutMs) <br> (BeamBreakArray array, Comparison comparison, int targetCount, double timeoutMs, double requiredStableMs) | Finishes once the ball count satisfies a comparison, so it can gate other actions in a KActionSet - "intake until we are holding three", or "wait until the robot is empty after shooting". | 0/9 |

**`actions/cameraVision`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `AprilTagCalibrationAction` | `Action` | (Limelight3A limelight, AllianceColor allianceColor) <br> (Limelight3A limelight, AllianceColor allianceColor, int targetTagId) <br> (Limelight3A limelight, AllianceColor allianceColor, HiveStateDetectionAction.Cell cell) | Tunes the Limelight's exposure and gain (black level is kept) for the Hive tags, in ~15 s. | 1/9 |
| `AprilTagDetectionAction` | `Action` | (OpModeUtilities opModeUtilities, AllianceColor allianceColor) <br> (OpModeUtilities opModeUtilities, AprilTagCamera camera) | AprilTag DETECTION only: runs the camera and keeps the tags of the newest frame. | 1/9 |
| `CheckHiveStateAction` | `Action` | private; use static factories `untilKnown(Cell, ms)`, `untilSettled(Cell[, ms])`, `untilUp(Cell[, ms])` | Waits on Limelight Hive-state vision for a Cell; build with untilKnown/untilSettled/untilUp (section 6). | 3/9 |
| `ClusterDetectionAction` | `Action` | (AllianceColor allianceColor) <br> (List<BallInformation> rawDetections, Point robotPosition, AllianceColor allianceColor) | Picks the best group of balls to drive to next. | 0/9 |
| `HiveStateDetectionAction` | `Action` | (AprilTagDetectionAction detection, Turret turret, AllianceColor allianceColor) | WHICH CELL IS UP (the Action, every frame): checked on the Cell we are looking at (the auto's look Cell on SharedData, else the Cell on the robot's half, by odometry) with ONE tag: red A 34, red B 33, blue A 42, blue B 41. | 1/9 |
| `VisionAction` | `Action` | (Supplier<T> resultSupplier, double timeoutSeconds) | Generic action that waits until a vision source gives a result (anything that is not null). | 0/9 |

**`actions/drivetrain`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `DriveTrainAction` | `Action` | none public (abstract) | Abstract base for PID drive actions (target, remaining distance, PID controller getters). Not instantiated directly. | 0/9 |
| `MoveStraightPIDAction` | `Action` | (DriveTrain driveTrain, double distanceMM) | Drives straight forward (+) or backward (-) along the start heading with X/Y/heading PID; done on settle, pass or timeout. | 4/9 |

**`actions/intake`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `DriveDirectionIntakeAction` | `Action` | (Intake intake) | Runs whichever intake side faces the way the robot drives (DriveDirectionIntakeController) every loop. (TeleOp) | 0/9 |
| `FlowerMoveAction` | `KActionSet` | (Intake intake, double waitBeforeMoveMS, double armPos) | Moves the Flower arm and the Flower's intake side (the back side) together: two KServoAutoActions with the same wait, so both start moving at the same time. | 1/9 |
| `FullFlowerAction` | `KActionSet` | (Stopper stopper, Intake intake, double intakeTimeMS, double power, FlowerMech flowerMech, DriveTrain driveTrain, Position flowerIntakePosition, Position flowerExitPosition) <br> (Stopper stopper, Intake intake, double intakeTimeMS, double power, FlowerMech flowerMech, DriveTrain driveTrain, Position flowerIntakePosition, boolean flowerSideOnly) | Drive to a Flower, push in with the arm down while intaking, wait, stop intake (section 6). | 5/9 |
| `IntakeDecisionAction` | `Action` | (ShootDecisionAction shootDecision) | Decides which place to intake from next by looking TWO trips ahead. | 1/9 |
| `IntakeFullAction` | `KActionSet` | (Stopper stopper, Intake intake, double timeMS, double power) <br> (Stopper stopper, IntakeModule side, double timeMS, double power) | Closes the stopper and runs one or both intake sides (lowered) at a power for a time. | 7/9 |
| `IntakeModuleLower` | `Action` | (IntakeModule side) | Lowers one intake side, done after IntakeConfig.PIVOT_MOVE_MS. | 6/9 |
| `IntakeModuleRaise` | `Action` | (IntakeModule side) | Raises one intake side. | 4/9 |
| `IntakeReady` | `Action` | (IntakeRun intakeRun) | Watches whether the feed reached its RPS (no longer a shot gate): done once IntakeRun reports either side within IntakeConfig.FEED_RPS_TOLERANCE of its target RPS. | 0/9 |
| `IntakeReverse` | `Action` | (Intake intake) | Runs both intake sides at -1 (spit out), done at once; something else must stop it. | 0/9 |
| `IntakeRun` | `Action` | (Intake intake, double targetRPS) <br> (Intake intake, Point targetPoint) | Pattern: ShooterRun, RPS only (no hood). | 0/9 |
| `IntakeStop` | `Action` | (Intake intake) <br> (IntakeRun intakeRun) <br> (IntakeFullAction intakeFullAction) | Stops an Intake, an IntakeRun or an IntakeFullAction, done at once. | 6/9 |
| `IntakeStow` | `KActionSet` | (Intake intake) | Stops both intakes, raises the Flower arm, then raises side A and side B (starting size, e.g. before parking). | 0/9 |
| `RunIntake` | `Action` | (Intake intake) | Runs both intake sides until something else stops them. (TeleOp/legacy) | 0/9 |
| `RunIntakeTime` | `Action` | (Intake intake, double timeMS, double power) <br> (IntakeModule side, double timeMS, double power) <br> (IntakeModule side, double timeMS, double power, boolean lowerFirst) | Runs the intake (both sides, or one side) at a power for a time, then stops it. | 0/9 |

**`actions/shooter`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `HoodSetAction` | `KActionSet` | (Shooter shooter, double hoodPos) | Moves the hood to a fixed raw servo position, clamped to MIN_HOOD..MAX_HOOD, done when the servo has had time to get there. | 0/9 |
| `ShootAllAction` | `KActionSet` | (Turret turret, Stopper stopper, Intake intake, Shooter shooter, ShooterRun shooterRun, TurretAutoAlign turretAutoAlign, double targetRPS, double targetHoodPos) <br> (Turret turret, Stopper stopper, Intake intake, Shooter shooter, ShooterRun shooterRun, TurretAutoAlign turretAutoAlign) | Full volley: shooter/turret/intake gates, open stopper, feed, close stopper (section 6). | 8/9 |
| `ShootDecisionAction` | `Action` | () | Decides where to shoot from and what to aim at: we always shoot into the Cell of the Hive that is UP. | 1/9 |
| `ShooterReady` | `Action` | (ShooterRun shooterRun) | Gate: done when ShooterRun is at speed, or after its timeout (default 1000 ms). | 1/9 |
| `ShooterRun` | `Action` | (OpModeUtilities opModeUtilities, Shooter shooter, double targetRPS, double targetHoodPosition) <br> (OpModeUtilities opModeUtilities, Shooter shooter, Point targetPoint, Point launchPoint) <br> (OpModeUtilities opModeUtilities, Shooter shooter, Point targetPoint) | Keeps the flywheel speed and hood set from the distance table each tick; never done by itself. | 9/9 |
| `ShooterStop` | `Action` | (ShooterRun shooterRun) <br> (Shooter shooter, ShootAllAction shootAllAction) | Stops the shooter and marks the ShooterRun (or ShootAllAction) done, at once. | 3/9 |

**`actions/shooter/pusher`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `CloseStopper` | `Action` | (Stopper stopper) | Closes the stopper and is done at once (does not wait for the servo). | 0/9 |
| `PushBall` | `KActionSet` | (Stopper stopper, Intake intake) <br> (Stopper stopper, Intake intake, DoubleSupplier shooterRpsError) | Feeds the held balls into the shooter: stop the intake, spin both sides against the closed stopper (PRE_FEED_MS), open the stopper with them still spinning, run side A and side B AT THE SAME TIME (each after its own delay, IntakeConfig.FEED_A_DELAY_MS / … | 1/9 |

**`actions/shooter/stopper`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `CloseStopperAction` | `KActionSet` | (Stopper stopper) | Set with one KServoAutoAction to STOPPER_SERVO_CLOSED_POS (waits for servo travel). | 0/9 |
| `OpenStopperAction` | `KActionSet` | (Stopper stopper) | Opens the stopper and is done when the servo has had time to get there. | 0/9 |

**`actions/turret`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `TurretAutoAlign` | `Action` | (OpModeUtilities opModeUtilities, Turret turret) <br> (OpModeUtilities opModeUtilities, Turret turret, Point target) | Points the turret at a field point on every update. | 9/9 |
| `TurretReady` | `Action` | (TurretAutoAlign turretAutoAlign) | Done once the turret is aligned. | 1/9 |
| `TurretSetAngle` | `Action` | (Turret turret, double angleDeg) | Points the turret at a fixed angle (deg, robot frame, clamped by Turret) and is done when it stops moving. | 0/9 |

**`cvv2`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `VisionRouteAction` | `Action` | (DriveTrain driveTrain, Stopper stopper, Intake intake, AllianceColor alliance, List<Point> exits) | CV V2 pickup, drop-in for VisionPickupAction (same setTimeoutMs / getEndReason / getStops / getBallEstimate). | 0/9 |

**`localization`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `ResetOdometryToLimelight` | `Action` | (Turret turret, boolean allowHeading, String source) | Overwrite odometry with the vision pose (HiveStateDetectionAction's window, SharedData.getVisionPose()) while the robot and turret are parked. | 0/9 |
| `ResetOdometryToPos` | `Action` | (Position zeroPos) | Snaps odometry to zeroPos. | 0/9 |

**`navigation`**

| Class | Extends | Public constructors | What it does | BIOBUZZ autos using it |
|---|---|---|---|---|
| `AdaptivePurePursuitAction` | `IPurePursuitAction` | (DriveTrain driveTrain) | Default path follower: plans in init, follows waypoints with a velocity profile (section 3). | 9/9 |
| `IPurePursuitAction` | `Action` | none public (abstract) | Abstract path-follower API: addPosition, setters (section 3). | used as the declared type of every path |
| `PurePursuitAction` | `IPurePursuitAction` | (DriveTrain driveTrain) <br> (DriveTrain driveTrain, double pidXY, double pidAngle) | Older path follower, no planning; default timeout effectively infinite. | 1/9 |
| `PurePursuitReady` | `Action` | (IPurePursuitAction purePursuitAction, int pointIndex, double distanceThresholdMM) <br> (IPurePursuitAction purePursuitAction, double distanceThresholdMM) | Gate: done when a path action is within a distance of one of its waypoints (or the last one), or the path is done. | 0/9 |
| `SpeedAdaptivePurePursuitAction` | `PurePursuitAction` | (DriveTrain driveTrain) | Enhanced Pure Pursuit Action that extends the original PurePursuitAction with speed-based adaptive look ahead radius and improved power calculation | 0/9 |


## 10. Open questions for the team (don't guess)
- Flower 3/4 positions (placeholders at (0,0)).
- Hive leg lean (100 mm placeholder) and deadzone size (108 mm placeholder).
- Whether flower spots should drop the `START_SHIFT_*` correction once someone re-measures them against the real start pose.
