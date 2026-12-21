# Quickstart: validating the Limelight fmap rezero

## 1. Laptop (no robot)

```
rtk ./gradlew :TeamCode:testDebugUnitTest --tests '*FieldMapTest' --tests '*TagLocalizerTest' --tests '*RezeroDecisionTest' --tests '*HiveStateDetectionActionTest'
```

Expected: everything passes. That proves:
- the maps load, with 16 tags × 2 poses, and match the old `AprilTagConfig` geometry to within 0.5 mm, for red and blue;
- the round trip works: known robot pose → fake Limelight data → solve → same pose (≤ 1 mm, ≤ 0.1°) at any turret angle (SC-001);
- the wrong candidate is never picked, and a tag at neither height reports BETWEEN;
- each rezero gate skips with the right reason;
- Hive-state behaviour is unchanged.

The 9 suites that already fail on master (sim, intake, flower, ...) are unrelated.

## 2. Deploy: one full install first

The `.fmap` files are app resources, and **Sloth doesn't ship resources** (`to_load.jar` holds only dex). The first time, and whenever a map changes, use **Run in Android Studio** (a full APK install). After that, Sloth deploys are fine.

If the maps are missing, the OpMode stops at INIT with `fieldmaps/... missing: full install needed`.

## 3. Robot run (~5 min, `LimelightTagPoseTest`)

```
 1. INIT  RB (red). Put the robot on the near corner (278, 188, 0°). PLAY.
 2. Push it 1–2 tiles in front of a red Cell (≤ 1.4 m from the tags). Wait 2 s.
    SANITY: camera height ≈ 384 ✓, pitch ≈ 35 ✓, spread ✓
       ✗ height metres off   → AXES_TARGET_TO_TAG is wrong (research R4). This affects heading only; the UP/DOWN pick and Hive vote use tag height and are unaffected
       ✗ pitch off, height OK → CAM_PITCH_DEG
 3. Tape-measure the robot pose. RESULT error PASS? (SC-002)
 4. Press A → "APPLIED x/y/θ", odometry = vision (SC-004)
 5. LB/RB a few times (turret ±10°, robot still) → the vision pose stays within 30 mm / 2° (SC-003)
 6. Push the robot while pressing A → "SKIPPED robotMoving"
 7. Stop. adb logcat -d | grep KLog_Vision_ > run.txt   (send it to Claude; it compares visX/visY with visXp/visYp)
```

`solve` on the screen (and `solveUs` in `Vision_Frame`) should stay under 1 ms (SC-005).

## 4. Then in TeleOp

GP2 left-stick click = rezero (x, y, θ). The rezero after `ShootAllAction` writes x/y only until `REZERO_HEADING_AFTER_SHOT` is switched on after step 3 passes.
