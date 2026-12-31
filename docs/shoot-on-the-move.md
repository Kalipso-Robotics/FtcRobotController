# Shoot on the move: tuning steps

The ball keeps the robot's speed while it flies, so the robot aims at a "virtual goal":
`goal - robot velocity * K * time of flight`. Time of flight is the 4th number of each row in
`ShooterInterpolationConfig.shooterData`. Everything below is on FtcDashboard (http://192.168.43.1:8080/dash).

## Before tuning K

1. Every row has a time of flight measured on slow-motion video (`docs/shooter-lut-howto.md`, step 5).
2. Shots standing still score at 3 distances. K cannot fix a bad table or a turret offset.
3. Zero odometry in the corner (GP2 B).

## Tune K

1. Run **Shoot On The Move Test** (group Tune). It is the normal TeleOp with shoot-on-the-move on.
2. Drive sideways past the Hive about 1.5 m away and press LB in the middle of the pass. Keep the same speed and
   direction, without turning, until the balls are out. Start at a medium speed.
3. Balls land **ahead** (the way you are driving): raise K. **Behind**: lower K. GP1 left stick click (up) / dpad left (down) = 0.05,
   or type `SOTMConfig.K` in Dashboard. A 100 mm miss at 1 m/s is about 0.15 K.
4. Do passes in **both** directions. If both miss to the same side, it is a turret offset, not K: fix it standing still
   (GP2 dpad left / right).
5. Then drive straight toward and away from the Hive and tune `SOTMConfig.K_FLYWHEEL` in Dashboard. Toward it: balls go
   **long** = raise it, **short** = lower it. Away from it is the other way round. Then go faster.
6. Copy the final `K` and `K_FLYWHEEL` into `SOTMConfig.java`: Dashboard values are lost when the app restarts.

## Turn it on or off

**`SOTMConfig.ENABLED = false` turns it off** and keeps `K`: normal aim, and LB waits for the turret and shooter. `K = 0` is off too.
Only TeleOp uses it, never the autos.

LB fires right away with shoot-on-the-move on: it waits for neither the shooter nor the turret. Let the flywheel spin up
before the first shot, or it falls short.

## The other values (`SOTMConfig`): only touch one if you see its symptom

| Value | Default | Raise it when | Lower it when |
|---|---|---|---|
| `MOTION_FIT_WINDOW_MS` (no effect with the OctoQuad: use `OctoConfig.VELOCITY_INTERVAL_MS`) | 200 | the turret jitters while driving | the aim is late when you speed up or brake |
| `MAX_SOLUTION_AGE_MS` | 300 | the screen says NO SOLUTION while driving | never |
| `MAX_ITERATIONS` | 6 | never, it settles in 3 or 4 | never |
| `TEST_DRIVE_POWER` | 1 | | you want slower, repeatable passes |

## Shot guard (`SOTMConfig`, "Shot guard")

While SOTM is on, LB fires right away as long as the turret is on its target. If it is in the middle of a swing, the shot goes when the
swing ends. If it starts a swing while balls feed (wrap-around, Cell switch, odometry reset), the stopper shuts. The `SOTM guard` line on
the driver's screen says why; logcat has `TeleOp_SotmGuard`.

- `stopSpray = false` turns all of this off.
- Measure `GUARD_TURRET_SPEED_DEG_S` first: there is no encoder, so "swinging" is worked out from it.

## Logs

`adb logcat -d | grep -E "SOTM_|Shot_|BadShot|event=dip"`

Every shot in auto and TeleOp, moving or not. Lines of one shot have the same `shotNum`.

- `SOTM_Config`: every setting, at the start and after each Dashboard edit
- `Shot_Start`: the shot was asked for, nothing is ready yet
- `SOTM_Fire`: the stopper opens
- `SOTM_Feed`: every 50 ms while the balls feed, to see what changed between ball 1 and ball 4
- `Shot_End`: the shot is over (`event=end`) or was cancelled (`event=aborted`). Adds `rpsMin`, `worstRpsBelow` and `worstTurretDeg` over the feed
- `event=dip`: one per flywheel dip, so about one per ball (two quick balls can be one dip). Every flywheel loop is in RobotLogs/ShooterLog_<date>.csv. `ShooterConfig.SHOT_LOG` turns both off

Which field answers what:

- too far or too short: `rps` against `targetRps`, `hoodServo` against `hood`, `lookupDist` against `realDist`, `volts`, `flywheelPower` (1 = no power left)
- left or right: `turretDeg` against `turretTargetDeg`, `turretMoving`, `turretClamped`, `trimDeg`, `bearingTrimDeg`. The turret has no encoder: `turretDeg` is where it was told to go
- the robot is not where it thinks: `cameraOffX`, `cameraOffY` (mm) and `cameraOffHeadingDeg` are camera minus odometry. Only trust them when `cameraAgeMs` is small
- wrong Cell: `cell` against `hiveUp`
- fired before it was ready: `shooterTimedOut`, `turretTimedOut`
- `BadShot`: GP1 dpad up marks a bad shot
