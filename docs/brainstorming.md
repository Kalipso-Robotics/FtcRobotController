# Brainstorming

Ideas only. Nothing here is built or tested. Slides for the state space ideas: `docs/research/state-space/`.

## 1. Auto-fire while driving (2026-12-29)

**Vision:** drive around with the double-sided intake running. The robot shoots by itself whenever the shot is good, so
the driver never has to think about shooting.

**One main check:** "if I fire now, how far will the balls miss?" Predict each of the 4 shots from position, velocity,
turn rate, turret angle, wheel speed and drag. Fire only if all are predicted to go in, there are balls, it is in range
and it knows the right goal. No pauses inside a volley.

**Now:** with shoot-on-the-move (SOTM) on, LB fires right away and waits for neither the shooter nor the turret.
SOTM is off by default.

**Build order**
1. Finish SOTM: measure flight times, tune `K`, fix the turret offset.
2. Log only: record when it would have fired, and compare with real makes and misses.
3. Hold LB to allow: it fires when the shot is good. This may be enough.
4. Fully automatic, with a button to block it.

**Part of it: predict the pose at release.** Position + velocity x delay for strafing, heading + turn rate x delay for
turning. The delay still has to be measured.

**Judge slides:** `docs/research/state-space/autofire-1-idea.png` and `autofire-2-control.png`.

**Worries**
- The turret can stop about 5 deg off (about 130 mm at 1.5 m) and has no sensor.
- The ball counter still needs its final robot test.
- The intake also feeds the shooter, so a volley takes it over for a moment.
- Not checked: the game rules on where we can shoot from.

## 2. Blend vision and odometry (2026-12-29)

**Idea:** a Kalman filter that blends odometry (smooth and fast, but drifts) with the AprilTag camera (no drift, but
jumpy, about 115 ms late, and only when it sees a tag). Today a re-zero replaces the position, and automatic re-zero is
off by default in TeleOp.

**Steps**
1. Compare each tag frame with where the robot was when the photo was taken. `PositionHistory` can look that up.
2. Measure tag noise at several distances.
3. Blend by noise. Try it on logs first, then log only on the robot.

**Worry:** blending does not fix a constant camera or turret angle error. Fix that first.

### Inside odometry: OctoQuad + dead wheels + IMU

**Already there:** the OctoQuad combines the dead wheels with its own gyro. `HeadingSelector` then checks that gyro
against the wheels every loop and drops spikes. It picks one source and does not average.

**Could improve, in this order**
1. Measure the noise values in `HeadingSelectorConfig` with `OdometryCalibration`. They are still marked TODO-measure.
2. Measure the Control Hub IMU's delay. Then it can be turned on as the backup (`HUB_ENABLED`, off now).
3. Only then try a heading Kalman filter that also estimates slow gyro drift. Keep the spike check in front of it.

**Limit:** only the dead wheels measure x and y, so no IMU can fix a wheel that slips or lifts. The camera can.

## Next question

Which first: the log-only auto-fire check, or the vision blend?
