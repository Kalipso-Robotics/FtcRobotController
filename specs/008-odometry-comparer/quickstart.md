# Quickstart: validating the Odometry Comparer

## Laptop

```bash
./gradlew :TeamCode:testDebugUnitTest --tests "*OdometryComparerTest*"
```

Expected: all green. Covered:
- straight push;
- pure spin (pod);
- arc;
- non-zero counts at seed (pose = start);
- invalid samples are not integrated;
- the hub held when invalid;
- agreement with the frozen `LegacyOdometry` math (fallback off) to 1e-9.

## Robot (Darren)

Deploy as usual.

1. **TeleOp baseline (SC-003):** run TeleOpRed for about 1 min.
   - Expect no `OdoCompare_*.csv` in RobotLogs.
   - Expect no `OdoCompare` lines in logcat (`adb logcat -s OdoCompare`).
   - The tick interval should be unchanged.
2. **Sign check (FR-002):** start `CompareOdometryTest`, keep still through calibration, press B on the tape mark, then turn the robot about 90° CW by hand.
   - Expect all three headings to read about +90°, and the screen spread to stay small.
   - If any heading reads −90°, stop: a sign is wrong.
3. **Lap (SC-001):** press B on the mark, drive a lap, return to the mark and press A.
   - The screen and the TRIAL row show errors for BOARD, MATCH, WHEEL, WHEEL_HUB, WHEEL_OCTO and the three headings.
4. **CHECK (optional):** with the second mark taped at `CHECK_X/Y_MM`, press X there.
5. **Cost (SC-004):** pull the file. Compare the median `interval_ms` and `read_ms` with step 1's tick numbers. The difference is the comparison's cost (mostly the hub read).

```bash
adb pull /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs ~/
```
