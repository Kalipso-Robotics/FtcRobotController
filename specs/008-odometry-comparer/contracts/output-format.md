# Contract: OdometryComparer output and API

## Public API (`localization.OdometryComparer`)

| Member | Thread | Contract |
|---|---|---|
| `OdometryComparer(OpModeUtilities ou, Position start)` | OpMode | Opens `RobotLogs/OdoCompare_<time>.csv` and writes the header. A file failure is not thrown (it sets `fileOk=false`). |
| `update(PodCounts, OctoImu, HubImu, double boardX, double boardY, Position match, double intervalMs, double readMs)` | odometry | Writes one tick row per call. Integrates only on valid board samples after seeding. |
| `matchPoseChanged(Position newMatch)` | odometry | Writes one `match_reset` event row. Track and heading state are untouched. |
| `reset(Position pose)` | OpMode | Sets every track and heading to `pose`, re-seeds on the next valid sample, and writes a `reset` event row. |
| `mark(String kind, Position truth)` | OpMode | Writes a `TRIAL` or `CHECK` event row with the errors from the current snapshot. |
| `getSnapshot()` | any | Returns the latest `Snapshot`, never null (empty before the first tick). |
| `close()` | odometry (executor finally) | Flushes and closes the file. Later calls are no-ops. |

`update`, `matchPoseChanged`, `reset`, `mark` and `close` are `synchronized`.

## CSV: `RobotLogs/OdoCompare_<yyyy_MM_dd__HH_mm_ss_SSS>.csv`

The header starts with `#` lines:

```
# OdoCompare v1  heading=CW+ rad  units=mm
# cpm_x=20.013 cpm_x2=20.046 cpm_y=20.142 track=152.40 tcp_x=-30.6 tcp_y=77.3 octo_scalar=1.02017 hub_scalar=1.032 mirror=1
# start x=.. y=.. th=..
```

Then one column-name line, then rows. Every row starts with `type` (`T` = tick, `E` = event).

Tick row columns, in order:

```
type,seq,t_ns,board_valid,hub_valid,
raw_x,raw_y,raw_x2,octo_h,octo_w,hub_yaw,hub_w,board_x,board_y,
head_octo,head_hub,head_pod,
board_x_f,board_y_f,board_th, match_x,match_y,match_th,
wheel_x,wheel_y,wheel_th, whub_x,whub_y,whub_th, wocto_x,wocto_y,wocto_th,
interval_ms,read_ms
```

- `raw_*`, `octo_*` and `hub_*` are the raw slot values, as published.
- `board_x`/`board_y` are the board pose in the robot frame (`toRobotFrame`).
- `*_f` and the remaining pose columns are field-frame poses in mm/rad.

Event row: `E,seq,t_ns,kind,truth_x,truth_y,truth_th,` followed by `err_x,err_y,err_th` for board, match, wheel, whub and wocto, then `err_th` for head_octo, head_hub and head_pod. For `reset` and `match_reset` the error fields are empty.

## Logcat: tag `OdoCompare`, `Log.i`, independent of KLog

```
seq=1234 ho=12.31 hh=12.05 hp=12.40 bx=.. by=.. wx=.. wy=.. whx=.. why=.. wox=.. woy=.. sp=8.2 dt=11.4 rd=2.1
event=TRIAL seq=.. ebx=.. eby=.. ebt=.. ewx=.. ... eho=.. ehh=.. ehp=..
event=reset|match_reset seq=.. x=.. y=.. th=..
```

- Headings are in degrees on logcat for readability. The CSV is in radians.
- Tick lines are written at most every `LOGCAT_PERIOD_MS` (100). Event lines are always written.
- `LOGCAT` (static final boolean, default true) turns off the logcat lines only.
