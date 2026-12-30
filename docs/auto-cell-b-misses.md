# Auto misses after shot 1 (come back to this)

Saved 2026-12-30. Status: cause not confirmed, no code changed.

Run: AdaptiveBranchingSoloAuto, 2026-12-30 01:14:37, K Load push `e126a6bf555c`.
Log: `kload-logs/fresh-2026-12-30_01-18-03-771-e126a6bf555c/logcat.txt` (it also has the TeleOp Red run from 01:15:26).

## What happened

Shot 1 aims at Cell A and tipped it. Shots 2 to 5 all aim at Cell B from about 1 m, and none of them tipped it.
B needs 2 makes to tip, so those four volleys made at most 1 together. This comes from the camera seeing which Cell is up; makes are not logged.

| Shot | Cell | Distance | RPS / target | Turret error at fire (camera estimate) | Tipped |
|---|---|---|---|---|---|
| 1 | A | 1465 mm | 55.0 / 55.6 | not moving | yes |
| 2 | B | 1046 mm | 52.1 / 52.2 | under 1 deg | no |
| 3 | B | 1175 mm | 52.1 / 52.7 | under 1 deg | no |
| 4 | B | 992 mm | 51.4 / 51.9 | about 4 to 9 deg, still swinging | no |
| 5 | B | 986 mm | 51.4 / 52.0 | about 4 to 8 deg, still swinging | no |

## Suspects

1. **Close shots at Cell B (main suspect, not confirmed).** In the TeleOp after it, B tipped on shots from about 1340 to 1730 mm.
   The only close B shot there (1214 mm) did not tip it. The close table rows (852 and 1116 mm) made 14/16 and 13/16, but only at Cell A.
2. **Turret still swinging at shots 4 and 5.** `Turret.isMoving()` guesses the arrival time (no encoder). The camera shows the turret
   gets there about 0.3 to 0.4 s later. Mostly settled when the first ball leaves, and shots 2 and 3 were settled and still failed,
   so this is probably not the whole cause.

Probably not the cause: wheel speed (within 1 RPS of target at every fire), odometry drift (camera and odometry about 30 to 50 mm apart on the B shots, less than on shot 1).

## Next test

Park at shot 4's spot: x 1183, y 551, heading -90. Let the turret settle, shoot 3 volleys at Cell B, write down if misses go short, long, left or right.

- They miss: tune the aim or the shooter table for close Cell B shots. The miss direction says which.
- They go in: the turret swing or arriving at speed is the cause. Wait about 0.3 s longer before shots 4 and 5.

Also: which way did the B shots miss in the 01:14 auto, if anyone remembers?
