# Data model: TwoTipSoloGardenSplit action graph

Legend: 🟢 reused class unchanged · 🟡 reused with a small change · 🔴 new.
"After" = `setDependentActions`. **Arm** = flower arm state while the action runs. Headings in `addPosition` are degrees.
Robot body: 337 wide, 252 front / back reach, half-diagonal ~303 mm (RobotFootprint). Arm is on the BACK.

## New constants (in TwoTipSoloGardenSplit)

| Name | Value | Kind |
|---|---|---|
| `PARTIAL_SHOOT_MS` | 450 TODO-measure | Dashboard double |
| `F1_BACKOFF_MM` | 150 TODO-measure (must exceed the arm's swing reach) | Dashboard double |
| `F1_EXIT_MM` | 150 TODO-measure | Dashboard double |
| `F2_EXIT_MM` | 150 TODO-measure: straight out of flower 2 before the U turns | Dashboard double |
| `FLOWER_1_FRONT` | `FLOWER_INTAKE_POSITION_1` = (1200, 430, 90°) | static final Position |
| `F1_EXIT_POS` | (1200, 155 + F1_EXIT_MM, 90°): plan start for the flower 2 drive | static final Position |
| `U_HIGH_POINT` | (750, 2300, -90°) (Darren: keep y 2300, straight back): end of `uTurn`, angle-locked. Measured corner reach 336 (278 back / 188 side) while turning → x ≤ 1086, leg at 1165 (79 mm) | static final Position |
| `U_MID_POINT` | (900, 900, -90°): down x 750..900 facing -y: side reach 188 → x ≤ 1058 beside the Hive, ~107 mm from the leg, far from the zone | static final Position |
| `CORNER_PARK_POS` | (300, 300, -90°) TODO-measure x: front toward the low-y wall, back + arm toward +y. Parking zone = x 0..300, y 600..1200; robot back edge at y 552, so the arm must reach > 48 mm past the back, and its x must be < 300 | static final Position |

Parking zone (Darren, 2026-12-10): x 0..300, y 600..1200, against the x = 0 wall. Every path keeps the body (reach up to 303) out of it.

Reused positions: `GARDEN_POS`, `FLOWER_INTAKE_POSITION_2` (463.5, 2300, 0°), `FLOWER_1_END` (1200, 155, 90°),
`FLOWER_2_END` (188.5, 2300, 0°), `FullFlowerAction.PUSH_IN_MM` (275).

## Graph

### Trip 0: preload → Cell A (copied)
| | Action | After | Arm |
|---|---|---|---|
| 🟢 | `delayBeforeStart` WaitAction | – | UP |
| 🟢 | `shooterRun` ShooterRun | delay | UP |
| 🟢 | `trip0Shoot` ShootAllAction → A | delay | UP |
| 🟢 | `intakeModuleRaiseFront` / `intakeModuleLowerBack` | delay | UP (back intake now down for the whole auto: interlock OK) |

### Trip 1: garden, 2 → Cell A
| | Action | After | Arm |
|---|---|---|---|
| 🟢 | `trip1GoToGarden` → `GARDEN_POS` | trip0Shoot | UP |
| 🟢 | `trip1IntakeFullAction` (back) | trip0Shoot | UP |
| 🟢 | `trip1StopIntake` | goToGarden | UP |
| 🟡 | `gardenShootA` ShootAllAction → A, `setShootTimeMs(PARTIAL_SHOOT_MS)` | goToGarden | UP |

### Trip 2: cross, 2 → Cell B
| | Action | After | Arm |
|---|---|---|---|
| 🟢 | `crossToFlower1` AdaptivePurePursuit, plan start `GARDEN_POS`: (550,1600,105) → (800,425,105) → `FLOWER_1_FRONT` | gardenShootA | UP |
| 🟢 | `f1FrontShootB` ShootAllAction → B | cross | UP |

### Trip 3: flower 1 → Cell B (straight drives only while the arm is out)
| | Action | After | Arm |
|---|---|---|---|
| 🟢 | `f1Away` MoveStraightPIDAction(+F1_BACKOFF_MM) | f1FrontShootB | UP |
| 🟢 | `f1ArmDown` KServoAutoAction DOWN | f1Away | UP → DOWN (robot still) |
| 🟢 | `f1Intake` IntakeFullAction (flower side) | f1Away | DOWN |
| 🟢 | `f1In` MoveStraightPIDAction(-(F1_BACKOFF_MM + PUSH_IN_MM)), finishOnPass, timeout 1000 | f1ArmDown | DOWN |
| 🟢 | `f1Wait` WaitAction(flower1IntakeMS) | f1In | DOWN |
| 🟢 | `f1StopIntake` IntakeStop | f1Wait | DOWN |
| 🟢 | `f1ShootB` ShootAllAction → B | f1Wait | DOWN (robot still) |
| 🟢 | `f1Lift` KServoAutoAction LIFT | f1ShootB | DOWN → LIFT (robot still) |
| 🟢 | `f1Out` MoveStraightPIDAction(+F1_EXIT_MM) | f1Lift | LIFT |
| 🟢 | `f1Stow` KServoAutoAction UP | f1Out | LIFT → UP (robot still) |

### Trip 4: flower 2
| | Action | After | Arm |
|---|---|---|---|
| 🟢 | `toFlower2` AdaptivePurePursuit, plan start `F1_EXIT_POS`: (700, 900, 0) → `FLOWER_INTAKE_POSITION_2` | f1Stow | UP (turns along the way) |
| 🟢 | `f2ArmDown` KServoAutoAction DOWN | toFlower2 | UP → DOWN (robot still) |
| 🟢 | `f2Intake` IntakeFullAction (flower side) | toFlower2 | DOWN |
| 🟢 | `f2In` MoveStraightPIDAction(-PUSH_IN_MM), finishOnPass | f2ArmDown | DOWN |
| 🟢 | `f2Wait` WaitAction(flower2IntakeMS) | f2In | DOWN |
| 🟢 | `f2StopIntake` IntakeStop | f2Wait | DOWN |
| 🟢 | `f2Lift` KServoAutoAction LIFT | f2Wait | DOWN → LIFT (robot still) |

Trips 3 and 4 share one private builder `buildFlowerIntake(name, pushMM, intakeMS)` in the OpMode
(arm DOWN → intake on → straight in → wait → stop); the caller sets the set's dependencies. Both flowers get identical arm logic.

### Trip 5: U-return, Cell B, park
| | Action | After | Arm |
|---|---|---|---|
| 🟢 | `f2Out` MoveStraightPIDAction(+F2_EXIT_MM) | f2Lift | LIFT (straight out before any turn) |
| 🟢 | `uTurn` AdaptivePurePursuit, plan start f2Out's end → `U_HIGH_POINT`, 5° lock | f2Out | LIFT (Darren's call; LIFT 0.655 is nearly DOWN 0.69; stow UP is a one-line option) |
| 🟢 | `uDescend` AdaptivePurePursuit, plan start `U_HIGH_POINT`: `U_MID_POINT` → `CORNER_PARK_POS` | uTurn | LIFT |
| 🟢 | `cornerShootB` ShootAllAction → B | uDescend | LIFT |
| 🟢 | `parkArmDown` KServoAutoAction DOWN | cornerShootB | LIFT → DOWN over the parking zone |

### Force park (27.3 s), replaces the single pure pursuit
| | Action | After | Arm |
|---|---|---|---|
| 🟡 | `forcePark` KActionSet (was one AdaptivePurePursuit to `PARK_POSITION`). Fires only if `parkArmDown` has not started (a finished park must not be un-parked); `FORCE_PARK_MS_LEFT` becomes a Dashboard knob, TODO-measure (longer than 2700: stow + up to ~2.4 m + lower) | – | |
| 🟢 | ↳ `fpStow` KServoAutoAction UP | – | → UP |
| 🟢 | ↳ `fpDrive` AdaptivePurePursuit: `U_MID_POINT` → `CORNER_PARK_POS` (precomputed from the last path's end; replans from the robot if it is > 300 mm away) | fpStow | UP |
| 🟢 | ↳ `fpArmDown` KServoAutoAction DOWN | fpDrive | UP → DOWN |

## Arm-state invariants (check against the tables)
1. A pure-pursuit drive runs only with the arm UP, except `uReturn` (LIFT, by request).
2. Every arm move depends on the drive before it being done, and the drive after depends on the arm move: the arm never moves while the robot drives.
3. Arm DOWN only while the back intake is down (lowered in trip 0, never raised here).
