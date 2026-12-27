# Shoot on the move: tuning steps

The ball keeps the robot's speed while it flies, so the robot aims at a "virtual goal":
`goal - robot velocity * K * time of flight`. Time of flight is the 4th number of each row in
`ShooterInterpolationConfig.shooterData`. Everything below is on FtcDashboard (http://192.168.43.1:8080/dash).

## Before tuning K

1. Every row has a time of flight measured on slow-motion video (`docs/shooter-lut-howto.md`, step 5).
2. Shots standing still score at 3 distances. K cannot fix a bad table or a turret offset.
3. Zero odometry in the corner (GP2 B).

## Tune K

1. Run **Shoot On The Move Test** (group Tune). It is the normal TeleOp with shoot-on-the-move on and passing off.
2. Drive sideways past the Hive about 1.5 m away and press LB in the middle of the pass. Keep the same speed and
   direction, without turning, until the balls are out. Start at a medium speed.
3. Balls land **ahead** (the way you are driving): raise K. **Behind**: lower K. GP1 dpad right / left = 0.05,
   or type `SOTMConfig.K` in Dashboard. A 100 mm miss at 1 m/s is about 0.15 K.
4. Do passes in **both** directions. If both miss to the same side, it is a turret offset, not K: fix it standing still
   (GP2 dpad left / right).
5. Then drive toward and away from the Hive, then go faster.
6. Copy the final K into `SOTMConfig.java`: Dashboard values are lost when the app restarts.

## Turn it on for matches

In `SOTMConfig.java` set `aimTurret = true` and `adjustShooterRPS = true`. Both default to false; the test OpMode
turns them on only for itself. Only TeleOp uses it, never the autos.

## The other values (`SOTMConfig`): only touch one if you see its symptom

| Value | Default | Raise it when | Lower it when |
|---|---|---|---|
| `MOTION_FIT_WINDOW_MS` | 60 | the turret jitters while driving | the aim is late when you speed up or brake |
| `SHOT_MAX_WAIT_MS` | 250 | shots fire before the shooter settles (the turret is never waited for) | LB feels slow |
| `SHOT_STABILIZE_MS` | 40 | RPS is still bouncing when it fires | LB feels slow |
| `SHOT_FORCE_MAX_RPS_ERROR` | 3 | shots wait too long after the 250 ms | the first ball falls short |
| `MAX_SOLUTION_AGE_MS` | 50 | the screen says NO SOLUTION while driving | never |
| `MAX_ITERATIONS` | 6 | never, it settles in 3 or 4 | never |
| `TEST_DRIVE_POWER` | 1 | | you want slower, repeatable passes |
| `TurretConfig.TELEOP_TOLERANCE_DEG` | 2 | LB waits on the turret | it fires while aimed slightly off |

## Logs

`adb logcat -d | grep -E "SOTM_|BadShot"`

- `SOTM_Config`: every setting, at the start and after each Dashboard edit
- `SOTM_Fire`: one line per shot, when the stopper opens
- `SOTM_Feed`: the same line every 50 ms while the balls feed, to see what changed between ball 1 and ball 4
- `BadShot`: GP1 dpad up marks a bad shot
