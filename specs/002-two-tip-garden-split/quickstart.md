# Quickstart: validate TwoTipSoloGardenSplit

## Build
```bash
./gradlew :TeamCode:testDebugUnitTest      # must stay green
```
Deploy as usual and pick **TwoTipSoloGardenSplit** from the Autonomous list.

## On-robot checks (in order; supervised, hand ready on stop)
1. **Arm safety first.** Run with no balls, field empty, and watch flower 1:
   - arm UP on arrival at `FLOWER_1_FRONT`;
   - drives away, arm DOWN with the robot still, drives in;
   - arm LIFT, drives out, arm UP;
   - turns toward flower 2 only after it's UP.
   If the arm touches the flower base, raise `F1_BACKOFF_MM` (Dashboard).
2. **Partial shot.** 4 balls after the garden. Count the balls into Cell A; expect 2. Tune `PARTIAL_SHOOT_MS`: too many balls → lower it; ball 3 pinched → move the cut to between balls 2 and 3.
3. **U-return.** Watch the clearance to the Hive legs and to the parking zone at `U_HIGH_POINT` / `U_MID_POINT`.
4. **Park.** The robot ends near (300, 300) facing -y, with the arm DOWN over the zone. Repeat with an early force park (temporarily lower `AUTO_LENGTH_MS` on the bench) to check the force-park set.

## Logs
```bash
adb logcat | grep -E "Shooting_ShootAction|servo_action|ActionTime|Auto_"
```
Each arm move logs `servo_action done`. Its time should come before the next drive's first `ActionTime` line.
