# Proposed shooter LUT

**Hood values here are from when MIN_HOOD was 0.23.** It became 0.28 on 2026-12-27 and 0.08 on 2026-12-28: subtract 0.15 from each, then add the 0.028 below.
**The table below is for one flywheel motor.** Two motors, runs of 2026-12-28 16:11 to 16:24 (current hood scale, Cell A, marked shots only):

```java
 852, 51.3, 0.2183, 400,   // 14/16
1116, 52.5, 0.1782, 500,   // 13/16
1303, 53.0, 0.1643, 550,   // 8/12: weakest, shoot again
1471, 55.67, 0.1523, 550,  // 16/20
1554, 56.4, 0.1418, 600,   // not shot: straight line between 1471 and 1716
1716, 57.7, 0.1213, 700,   // 8/8 at turret offset -1.
2269, 61.45, 0.1154, 770,  // 16/16
```

One-motor table, old hood scale:

Updated 2026-12-26 from the runs up to 18:28. The same lines are `// proposed:` comments in `ShooterInterpolationConfig.shooterData`.
Refresh the numbers: `python3 docs/lut/lut_evidence.py --pull` (robot connected).

```java
// distance, rps, hood, tof
 847, 49.0, 0.3380, 400,   // 8/8 at 48.7 and 49.2 RPS. The table keeps 49.3: no comment there
1116, 50.0, 0.2973, 504,   // 12/12
1305, 50.5, 0.2832, 550,   // 12/12
1465, 53.5, 0.2721, 550,   // 37/40 at 53.0 to 54.0 RPS (1462 to 1465 mm)
1554, 53.4, 0.2571, 592,   // 12/12
1760, 55.6, 0.2370, 694,   // 12/12 at 55.6 to 56.1 RPS, hood 0.2364 to 0.2389, turret offset -2
2293, 59.1, 0.2353, 770,   // 7/8: 2317 mm Dec 26 4/4 + 2269 mm Dec 24 3/4 (hood converted). Needs 2 more marked volleys
```

All made counts are marked shots on the new hood range, except the Dec 24 part of 2293. They assume 4 balls per volley, because
the logs always record 0 balls loaded. tof is not measured: it is the table's own column, interpolated to the new distances.

## Notes

- **1760 mm.** The scoring volleys left at 54.3 to 55.7 RPS. At 57.6 RPS and hood 0.249 it made 7/8, but the wheel only reached
  55.0 to 55.7, so that target is out of reach. All marked shots there used turret offset -2, which the table cannot hold.
- **Not used:** hood values logged on Dec 26 before 16:44 (the servo stopped at 0.264 while the log kept the requested value),
  717 to 720 mm (unmarked, hood past the 0.34 hard stop), and all unmarked volleys (not counted as misses).
- Dec 24 hood values are converted from the old range with a linear guess.
