# Implementation Plan: TwoTipSoloGardenSplit auto

**Branch**: master (uncommitted; Darren owns git) | **Date**: 2026-12-10 | **Spec**: [spec.md](spec.md)

## Summary
A new autonomous OpMode, copied from TwoTipSoloAuto's not-tipped branch. Preload goes to A. At the garden, 2 balls go to A and 2 stay on board; those 2 go to B from in front of flower 1. Flower 1's balls go to B in place. Flower 2's balls go to B from the corner after a U around the parking zone, and the arm ends over the zone. The only shared-code change is one setter on ShootAllAction. Everything else is existing actions composed in the OpMode.

## Technical Context
**Language/Version**: Java 8 (FTC SDK, Android)
**Primary Dependencies**: FTC SDK, FTC Dashboard (`@Config`), the repo's action framework (KActionSet, KServoAutoAction, MoveStraightPIDAction, AdaptivePurePursuitAction, ShootAllAction, IntakeFullAction, IntakeStop, WaitAction)
**Testing**: `./gradlew :TeamCode:testDebugUnitTest` must stay green; behavior verified on the robot (no sim)
**Target Platform**: REV Control Hub
**Constraints**: 30 s auto; no Gradle edits; arm never moves while driving; no unit test for the OpMode (no sim harness for autos)
**Scale/Scope**: 1 new file (~350 lines, mostly copied), 1 method added

## Constitution Check
`.specify/memory/constitution.md` is the unfilled template. Gated against `docs/biobuzz-robot-handoff.md` hard rules instead:

| Rule | Status |
|---|---|
| 1. Copy an existing class's pattern | ✅ Pattern source: TwoTipSoloAuto (OpMode), `setShooterReadyTimeoutMs` (setter) |
| 2. Reuse, don't re-implement | ✅ Only existing actions; one private builder replaces copy-pasting the flower sequence twice |
| 3. Edit in place, no duplicates | ⚠️ A second auto OpMode is a duplicate. Justified: Darren asked for a separate OpMode so TwoTipSoloAuto stays runnable. Not a module duplicate |
| 4. Hardware owns safety | ⚠️ KServoAutoAction bypasses `FlowerMech.lower()`. Same as every existing auto; safety rests on the back intake never being raised here (research R4) |
| 7. Placeholders explicit | ✅ Every new tuned value is `// TODO-measure` |

Post-design re-check: no new violations.

## Project Structure

### Documentation
```text
specs/002-two-tip-garden-split/
├── spec.md, plan.md, research.md, data-model.md, quickstart.md
└── tasks.md   (/speckit-tasks)
```
No contracts/: internal OpMode, no external interface.

### Source Code
```text
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics/
├── biobuzz/TwoTipSoloGardenSplit.java      🔴 new
└── actions/shooter/ShootAllAction.java      🟡 + setShootTimeMs(double)
```

## Complexity Tracking
| Item | Why | Simpler option rejected because |
|---|---|---|
| Force park as KActionSet (3 actions) | Arm UP before driving, DOWN at the corner | A single pursuit drives with the arm possibly DOWN, into the parking zone |
| `buildFlowerIntake` private builder | Both flowers get identical arm logic | Writing it twice lets the two copies drift apart |
