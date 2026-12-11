# Feature Specification: TwoTipSoloGardenSplit auto

**Feature Branch**: master (no feature branch; Darren owns git)
**Created**: 2026-12-10
**Status**: Draft, design agreed in chat, advisor-reviewed
**Input**: Duplicate TwoTipSoloAuto into TwoTipSoloGardenSplit: split the garden balls 2 at Cell A / 2 at Cell B, then flower 1 -> Cell B, flower 2 -> back around the parking zone -> Cell B from the corner, flower arm over the parking zone.

## Field reference (from FieldConfig / ShooterConfig, field mm)

| Thing | Point | End |
|---|---|---|
| Cell A `TARGET_POINT_1` | (1457, 2115) | high y |
| Cell B `TARGET_POINT_2` | (1457, 1505) | low y |
| Flower 1 `FLOWER_1_POINT` | (1200, 30) | low y wall |
| Flower 2 `FLOWER_2_POINT` | (63.5, 2400) | low x wall, high y |
| Start / Garden | (778, 3246) / (250, 3230) | high y |
| Corner zero `CORNER_ZERO_POSITION` | (278, 188, 0) | low x, low y |
| Hive footprint | x 1165..2421, y 1298..2288 (leg lean grows the leg boxes inward) | middle |

Flower arm is on the BACK intake side (`ModuleConfig.FLOWER_SIDE = BACK`). Arm positions: `UP_POS` 0.44 (stowed), `LIFT_POS` 0.655 (nearly out), `DOWN_POS` 0.69 (sweeping).

## User Scenarios & Testing

### User Story 1 - Garden split (Priority: P1)
After the preload, the robot intakes the garden, shoots only 2 of the 4 balls at Cell A, carries the other 2 across and shoots them at Cell B from just in front of flower 1.

**Independent Test**: Full run; count balls into Cell A from the garden shot (expect 2) and Cell B from the flower 1 front shot (expect 2).

**Acceptance**:
1. **Given** 4 balls after the garden, **When** the garden shot runs with `PARTIAL_SHOOT_MS`, **Then** 2 balls leave and 2 stay behind the closed stopper.
2. **Given** 2 balls held, **When** the robot reaches `FLOWER_1_FRONT` with the arm UP, **Then** it shoots both at Cell B.

### User Story 2 - Flower 1 (Priority: P1)
From `FLOWER_1_FRONT` (arm UP): drive straight away, arm DOWN, drive straight in with the intake on, shoot at Cell B in place, arm to LIFT, drive straight out, arm UP (stowed).

**Acceptance**: the arm is never DOWN or LIFT while the robot turns or drives a path; it only moves between straight drives.

### User Story 3 - Flower 2, U-return, corner park (Priority: P2)
Arm UP, drive to flower 2 while turning, arm DOWN, drive straight in with the intake on, arm to LIFT, drive a U back that stays out of the parking zone and clear of the Hive legs, finish at `CORNER_PARK_POS` (~300, 300, -90 deg), shoot at Cell B, arm DOWN over the parking zone.

### Edge Cases
- **Force park** (27.3 s): arm UP, drive the safe U-tail to `CORNER_PARK_POS`, arm DOWN. Never the old `PARK_POSITION` (300, 1100), which is inside the parking zone.
- **Partial shot ends mid-ball**: the stopper closes on ball 3. `PARTIAL_SHOOT_MS` is tuned on the robot so the window ends between balls 2 and 3.
- **Flower interlock**: the arm may only be DOWN while the back intake is down. The back intake is lowered in trip 0 and nothing in this auto raises it (`IntakeStop` / `Intake.stop()` do not raise).

## Requirements

### Functional Requirements
- **FR-001**: New OpMode `biobuzz/TwoTipSoloGardenSplit.java`, copied from TwoTipSoloAuto; no Hive check, no tipped branch, no `PickByHiveAction`.
- **FR-002**: `ShootAllAction.setShootTimeMs(double)` sets that shot's feed window; default stays `IntakeConfig.shootTimeMS`, so other autos are unchanged.
- **FR-003**: Every arm move that a drive depends on is a `KServoAutoAction` the drive lists in `setDependentActions` (KServo.isDone waits out the estimated travel time).
- **FR-004**: The arm is UP during every pure-pursuit drive except the return U (LIFT, per Darren) and the final corner approach (LIFT).
- **FR-005**: Both flowers use the same in-OpMode sequence (arm DOWN, then drive straight in with intake on, wait, stop intake). FullFlowerAction is not used: it lowers the arm while the push-in already drives.
- **FR-006**: Return U waypoints keep the robot body (half-diagonal ~303 mm) out of the Hive leg boxes while y is in 1298..2288, and out of the parking zone.
- **FR-007**: All new positions are `static final Position`; tuned numbers (`PARTIAL_SHOOT_MS`, backoff/exit mm, waits) are Dashboard `public static double`, marked TODO-measure.

### Key Entities
- Action graph (see data-model.md): the ordered list of actions and their dependencies.

## Success Criteria
- **SC-001**: Compiles, `./gradlew :TeamCode:testDebugUnitTest` stays green.
- **SC-002**: On the robot, through flower 1, the arm never touches flower 1's base or the Hive (watch + `servo_action` logs).
- **SC-003**: The robot ends with its body in the corner and the arm over the parking zone, either by the normal end or by force park.

## Assumptions
- Parking zone = x 0..300, y 600..1200 against the x = 0 wall (Darren, 2026-12-10).
- Cell B has no LUT data (only Cell A was measured), so Cell B shot accuracy is untuned and out of scope.
- 5 shots + 2 flowers may not fit in 30 s; the force park is the expected ending until timing is measured.
