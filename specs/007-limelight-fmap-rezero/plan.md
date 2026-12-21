# Implementation Plan: Limelight rezero from bundled field maps

**Branch**: `master` (no branch; Darren owns git) | **Date**: 2026-12-20 | **Spec**: [spec.md](spec.md)
**Input**: Feature specification from `specs/007-limelight-fmap-rezero/spec.md`

## Summary

The four Limelight `.fmap` files get bundled as app resources and loaded once into a `FieldMap` that holds each tag's two possible poses (UP and DOWN). Each tag in each frame then goes through two steps:
- **3D, positions only, no Euler angles:** pick the candidate that puts the camera at its real height, giving the camera's pose on the field;
- **2D, DECODE style:** `camera → turret → robot`, with explicit inverses.

Samples from the last 1 s while the turret was still are combined by median. A rezero overwrites odometry x, y and θ when the robot and turret are still and the tags agree. `LimelightTagPoseTest` gets rewritten so the screen follows the chain and says PASS or FAIL. Every number on it also appears in `key=value` logs.

```
 INIT   fieldmaps/*.fmap ─Gson─► FieldMap (16 tags × UP/DOWN, 3×3 rot + pos)
 FRAME  Limelight p (cam in tag), t (tag in cam)
          ─► tag height (levelled t, proven) ─► UP / DOWN / BETWEEN ─────────► Hive vote (our 8 tags, unchanged)
          ─► FieldMap.solveCamera: AXES·p → camInField (camZ = sanity only) → yaw from bearings
          ─► TagLocalizer chain: camInField ─CAM_IN_TURRET⁻¹─► turret ─turretInRobot(a)⁻¹─► robot (θ)
                                 t ─cam→turret→robot─► tagInRobot (for x/y)
          ─► VisionWindow (robot+turret still, else clear): θ = median; x/y = median(tagField − R(θ)·tagInRobot)
 REZERO RezeroDecision.decide(gates) ─► write WheelIMU+Wheel ─► recheck next loop (≤1 rewrite)
```

## Technical Context

**Language/Version**: Java 8 language level (FTC SDK 11.0.0, Android Control Hub)
**Primary Dependencies**: FTC SDK `Limelight3A` / `LLResultTypes`; Gson (already used by `DecideParams`)
**Storage**: 4 `.fmap` JSON resources (~6 KB each) in `TeamCode/src/main/resources/fieldmaps/`
**Testing**: JUnit 4 in `TeamCode/src/test/java` (`testDebugUnitTest`); robot run per `quickstart.md`
**Target Platform**: REV Control Hub (Android), Limelight 3A at about 13 fps
**Project Type**: FTC robot code (single Gradle module `TeamCode`)
**Performance Goals**: solve ≤ 1 ms per frame (SC-005); no file or JSON work after INIT; no per-frame array allocation in the window
**Constraints**: no Gradle edits; no commits (Darren owns git); Sloth ships no resources (full install needed for maps); KLog off in matches
**Scale/Scope**: 16 tags, 2 candidates each, ≤ ~6 tags per frame, 64-sample window

## Constitution Check

*GATE: Must pass before Phase 0 research. Re-check after Phase 1 design.*

`.specify/memory/constitution.md` is an unfilled template, so the gates come from the team's standing rules (same as spec 006):

| Gate | Status |
|---|---|
| Never edit Gradle; never commit, push or branch | PASS. Resources need no Gradle change (the `autoparams/` precedent). Work stays uncommitted on master. |
| Reuse helpers before writing new ones (`MathFunctions`, `Position`) | PASS. Uses `angleWrapRad`, `toNewFrame`, the Gson resource load. Adds only `Position.inverse()`, which doesn't exist (checked). |
| Measured constants are protected | PASS. `CAM_HEIGHT_MM`, `TURRET_REL_CAM_POS` and `ROBOT_REL_TURRET_POINT` are read, not changed. |
| No laptop sim; desk tests are JUnit only | PASS. |
| Darren runs the robot | PASS. Robot steps are in `quickstart.md`. |
| Calibration and test OpModes are hand-pushed (no powered drive) | PASS. The test only moves the turret. |
| Match behaviour of autos unchanged | PASS. The Hive vote keeps the proven tag-height check (R8) and doesn't depend on the axes or the field map. Missing maps disable the rezero only and never crash a match OpMode (FR-015). |

**Post-design re-check**: still PASS. Phase 1 added one config flag (`REZERO_HEADING_AFTER_SHOT`) and no new hardware access.

## Project Structure

### Documentation (this feature)

```text
specs/007-limelight-fmap-rezero/
├── spec.md
├── plan.md            # this file
├── research.md        # R1–R9 decisions
├── data-model.md      # FieldMap, TagPose, TagFix, VisionWindow, VisionPose, RezeroResult, config
├── quickstart.md      # laptop + robot validation
├── contracts/
│   └── test-opmode-screen-and-logs.md
└── tasks.md           # /speckit-tasks
```

### Source Code

```text
TeamCode/src/main/resources/fieldmaps/            NEW  4 × .fmap (copied from ~/Downloads)
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/kalipsorobotics/
├── math/Position.java                             + inverse()
├── vision/apriltag/
│   ├── FieldMap.java                              NEW  load once, candidates, step A (solveCamera)
│   ├── TagLocalizer.java                          NEW  DECODE chain + TagFix per observation
│   ├── VisionWindow.java                          NEW  64-slot ring, median, spread
│   ├── TagObservation.java                        + camInTag (p) metres, keep tagRelCam (t)
│   └── LimelightAprilTagCamera.java               pass p from getCameraPoseTargetSpace()
├── localization/
│   ├── RezeroDecision.java                        NEW  pure gates → RezeroResult
│   └── ResetOdometryToLimelight.java              offset → overwrite + recheck
├── actions/cameraVision/HiveStateDetectionAction.java   solve() → TagLocalizer; window → VisionWindow; vote source = TagFix.status
├── decode/configs/AprilTagConfig.java             + new constants; − tagFieldXYZ and the offset constants
├── utilities/SharedData.java                      fix/offset slots → VisionPose slot
├── decode/TeleOpRed.java                          limelightFixText() reads VisionPose
├── actions/shooter/ShootAllAction.java            ResetOdometryToLimelight(turret, allowHeading = REZERO_HEADING_AFTER_SHOT)
└── test/cameraVision/
    ├── LimelightTagPoseTest.java                  rewritten per contract
    └── LimeLightTest.java                         adapt to VisionPose (or delete if Darren agrees)
TeamCode/src/test/java/org/firstinspires/ftc/teamcode/kalipsorobotics/
├── vision/FieldMapTest.java                       NEW
├── vision/TagLocalizerTest.java                   NEW  round trip (SC-001)
├── localization/RezeroDecisionTest.java           NEW
├── actions/cameraVision/HiveStateDetectionActionTest.java   ported to FieldMap-made observations
└── vision/AprilTagConfigTest.java                 drop tagFieldXYZ cases (covered by FieldMapTest)
```

**Structure Decision**: Pure math lives in four small, laptop-testable classes: `FieldMap`, `TagLocalizer`, `VisionWindow` and `RezeroDecision`. Hardware-touching classes only feed them inputs and apply their outputs. Each class answers one question: where are the tags, where is the robot according to one tag, what do the tags agree on, and is it safe to write.

## Complexity Tracking

None. Four new classes replace about 400 lines of `solve()`, window and offset code in `HiveStateDetectionAction`.
