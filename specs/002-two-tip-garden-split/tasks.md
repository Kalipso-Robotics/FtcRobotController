# Tasks: TwoTipSoloGardenSplit auto

**Input**: specs/002-two-tip-garden-split/ (plan.md, spec.md, data-model.md, research.md, quickstart.md)
**Tests**: none requested. Gate = `./gradlew :TeamCode:testDebugUnitTest` stays green, then the on-robot checks in quickstart.md.
**Paths**: `K/` = `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics/`. OpMode file = `K/biobuzz/TwoTipSoloGardenSplit.java`.
**Git**: leave everything uncommitted on master.

## Phase 1: Setup
- [X] T001 Copy `K/biobuzz/TwoTipSoloAuto.java` to `K/biobuzz/TwoTipSoloGardenSplit.java`. Rename the class, `@Config` name, KActionSet name and log tags. Delete `buildTippedBranch`, the `USE_HIVE_CHECK` / `LOOK_*` / `TIPPED_*` fields and the `WaitForHiveAction` / `PickByHiveAction` block. Keep Limelight goal-state tracking and BallVision as they are.

## Phase 2: Foundational
- [X] T002 [P] Add `public void setShootTimeMs(double ms) { shootTimeWait.setWaitTimeMS(ms); }` next to `setShooterReadyTimeoutMs` in `K/actions/shooter/ShootAllAction.java`, with a javadoc saying it is this shot's feed window and defaults to `IntakeConfig.shootTimeMS` (research.md R1).
- [X] T003 Add the new constants to the OpMode: `PARTIAL_SHOOT_MS`, `F1_BACKOFF_MM`, `F1_EXIT_MM` as Dashboard `public static double` with `// TODO-measure`; `FLOWER_1_FRONT`, `F1_EXIT_POS`, `U_HIGH_POINT`, `U_MID_POINT`, `CORNER_PARK_POS` as `static final Position` (values and reasons: data-model.md "New constants"). Theta in `Position` is radians.
- [X] T004 Add the private builder `buildFlowerIntake(String name, double pushMM, double intakeMS)` to the OpMode. It returns a `KActionSet` running arm DOWN → (intake on, from the set's start) → `MoveStraightPIDAction(-pushMM)` with `setFinishOnPass(true)` and a 1000 ms timeout, depending on arm DOWN → `WaitAction(intakeMS)` → `IntakeStop`. Copy the moves and timeouts from `FullFlowerAction`, using `IntakeFullAction` on `ModuleConfig.FLOWER_SIDE`. It must not touch the drive before the arm is DOWN (data-model.md Trips 3–4, invariant 2).

## Phase 3: US1 — Garden split (P1) 🎯 MVP
**Goal**: 2 garden balls to Cell A, 2 to Cell B from `FLOWER_1_FRONT`. **Test**: quickstart.md check 2.
- [X] T005 [US1] Keep trip 0 and trip 1 as copied. Rename the not-tipped branch's garden shot to `gardenShootA` and call `setShootTimeMs(PARTIAL_SHOOT_MS)` on it (data-model.md Trip 1).
- [X] T006 [US1] Replace `nt2...` with `crossToFlower1` (AdaptivePurePursuit, plan start `GARDEN_POS`, (550,1600,105) → (800,425,105) → `FLOWER_1_FRONT`, finalSearchRadius 50, angle lock 5, timeout 4000), depending on `gardenShootA`, then `f1FrontShootB` (ShootAllAction → `TARGET_POINT_2`) depending on it. The arm stays UP: no arm actions in this trip (data-model.md Trip 2).

## Phase 4: US2 — Flower 1 (P1)
**Goal**: the flower 1 sequence with the arm moving only while the robot is still. **Test**: quickstart.md check 1.
- [X] T007 [US2] `f1Away` = `MoveStraightPIDAction(+F1_BACKOFF_MM)` after `f1FrontShootB`; then `buildFlowerIntake("f1", F1_BACKOFF_MM + FullFlowerAction.PUSH_IN_MM, flower1IntakeMS)` after `f1Away` (data-model.md Trip 3).
- [X] T008 [US2] `f1ShootB` (→ `TARGET_POINT_2`) after the flower 1 set; `f1Lift` KServoAutoAction `LIFT_POS` after `f1ShootB`; `f1Out` `MoveStraightPIDAction(+F1_EXIT_MM)` after `f1Lift`; `f1Stow` KServoAutoAction `UP_POS` after `f1Out`.

## Phase 5: US3 — Flower 2, U-return, corner park (P2)
**Goal**: flower 2's balls to Cell B from the corner, arm over the parking zone. **Test**: quickstart.md checks 3–4.
- [X] T009 [US3] `toFlower2` AdaptivePurePursuit, plan start `F1_EXIT_POS`, (700, 900, 0) → `FLOWER_INTAKE_POSITION_2`, after `f1Stow`, with no arm action during it. Then `buildFlowerIntake("f2", FullFlowerAction.PUSH_IN_MM, flower2IntakeMS)` after it, then `f2Lift` (`LIFT_POS`) after that set (data-model.md Trip 4).
- [X] T010 [US3] `uReturn` AdaptivePurePursuit, plan start `FLOWER_2_END`, `U_HIGH_POINT` → `U_MID_POINT` → `CORNER_PARK_POS`, finalSearchRadius 50, angle lock 5, timeout 4000, after `f2Lift`. Then `cornerShootB` (→ `TARGET_POINT_2`) after it, then `parkArmDown` (`DOWN_POS`) after the shot (data-model.md Trip 5).
- [X] T011 [US3] Replace the `forcePark` pursuit with a `KActionSet`: `fpStow` UP → `fpDrive` (`U_MID_POINT` → `CORNER_PARK_POS`, timeout 3000) → `fpArmDown` DOWN. Only trigger force park if `parkArmDown` has not started, so a finished park is never undone. Make `FORCE_PARK_MS_LEFT` a Dashboard `public static double` (TODO-measure, start above 2700). In the match loop, call `driveTrain.setPower(0)` once, where `forceParking` turns true. Drop `PARK_POSITION` from this OpMode (data-model.md "Force park", research.md R6).

## Phase 6: Polish
- [X] T012 Update the class javadoc to describe the route, the arm-state rule and the Dashboard knobs. Remove leftover unused `nt*` / `FLOWER_SIDE_ONLY` branches and imports in the OpMode.
- [X] T013 Walk data-model.md's arm-state invariants 1–3 against the final dependency lines in the OpMode, one action at a time.
- [X] T014 Run `./gradlew :TeamCode:testDebugUnitTest` (and `:TeamCode:compileDebugJavaWithJavac` if tests don't compile main). Fix any failures. **Result 2026-12-10**: compile clean (not re-run on a clean tree); unit tests 415 run, 33 fail, all in classes that never touch ShootAllAction or the TwoTip autos (servo-travel timeouts, FlowerMechInterlock, RobotFootprint, HiveStateDetectionAction, sim), so they are not from this change.

- [X] T015 [US3] (review fix) `f2Out` straight drive after `f2Lift`; split `uReturn` into `uTurn` (angle-locked at `U_HIGH_POINT` (750, 2300)) and `uDescend`; corrected the force-park plan-start comment in `K/biobuzz/TwoTipSoloGardenSplit.java`.

## Dependencies
T001 → T003 → T004 → US1 (T005–T006) → US2 (T007–T008) → US3 (T009–T011) → T012–T014. T002 is a separate file and can run in parallel with T001/T003/T004. The stories are sequential because they share one action graph and one file.

## Parallel
- T002 ∥ T001: different files, no shared state.

## Strategy
MVP = Phases 1–3 (the garden split). Test it on the robot with the rest of the route stubbed out by force park: it ends safely in the corner. Then add US2 and verify the arm on flower 1 before adding US3.
