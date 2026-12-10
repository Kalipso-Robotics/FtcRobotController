# TwoTipSoloAuto: wrong shoot position after flower 2 (2026-12-09)

Based on reading the code only. No log was captured: the robot dropped off adb and reconnecting timed out.

## What was seen

- After flower 2, the robot oscillates at the shoot position and shoots from a bad spot.
- After stopping the auto, odometry checked in TeleOp was off by 100–200 mm in x and y. Heading error was negligible.
- CompareOdometryTest, driven for a similar length of time, shows about 1 inch of x/y error and negligible heading error.

## Why loop time can't cause the drift

- The robot uses the OctoQuad localizer (`OdometryConfig.USE_OCTOQUAD = true`).
- The board tracks the pose itself. `OctoQuadOdo.updateAll()` runs on its own thread (`OpModeUtilities.runOdometryExecutorService`) and only copies the board's changes into SharedData. A slow auto or TeleOp loop doesn't change where odometry thinks the robot is.
- A failed OctoQuad read (bad CRC) doesn't lose movement either. The pose holds, and the next good read covers the whole change since the last good one.
- CompareOdometryTest uses the same OctoQuad pods and IMU, so its ~1 inch result does show the pods and math are fine during normal driving.

## Likely causes, most likely first

1. **The flower 2 push-in.** The trip drives into the flower and bounces off its back. An impact like that can make the odometry pods skip or briefly lift off the floor. That gives x/y error with no heading error, because heading comes from the IMU. CompareOdometryTest has no collisions, which is why it looks clean.
2. **TeleOp may have moved the pose before it was checked.** In TeleOp, auto-rezero is on by default (`ShooterConfig.TELEOP_AUTO_REZERO_DEFAULT = true`). Every `ShootAllAction` then runs `ResetOdometryToLimelight`, which shifts x/y by the Limelight offset and leaves heading alone. If you shot in TeleOp before checking, the 100–200 mm error may not all be from auto. Autos never rezero this way (`enableLimelightZeroing` defaults to false).
3. **The robot may be running old code.** In the last run log, the path to the shoot spot had y=0. The code has `B_SHOOT_POS` at y=150 (y=250 in the earlier git versions). If the robot is still on an old build, it drives to the wrong spot even with perfect odometry.
4. **Loop time probably explains the oscillation, not the offset.** A slow auto loop makes the path follower overshoot and hunt near the target. `nt2GoToShoot` has a tight finish window (`setFinalSearchRadiusMM(50)`, `setFinalAngleLockingThresholdDeg(5)`), which makes this worse. In the earlier log it hunted for the full 4000 ms timeout.

## Code change

`biobuzz/TwoTipSoloAuto.java` now logs one line per main loop:

```
Loop_Speed: <ms>ms odoBad=<invalid OctoQuad reads so far>
```

It uses the same `Loop_Speed` tag TeleOpRed already logs, so auto and TeleOp loop times compare directly. It compiles; it is not committed.

## Next run

1. Reconnect adb with `adb connect 192.168.43.1:5555`, then run `adb logcat -G 16M` (the last capture only kept the final 1.7 s).
2. Make sure the current build is on the robot (check for the shoot path ending at y=150).
3. Right after auto ends, put the robot on a known spot before shooting in TeleOp, or first turn auto-rezero off with the GP2 right stick click.
4. In the log, check:
   - `Loop_Speed` in auto compared with TeleOp.
   - Whether `odoBad` climbs.
   - The `Odometry` pose just before and just after the flower 2 push-in. A jump there confirms cause 1.
5. If cause 1 is confirmed, stop driving into the flower so hard: lower the push-in distance or speed, or end the push-in on contact instead of driving through.
