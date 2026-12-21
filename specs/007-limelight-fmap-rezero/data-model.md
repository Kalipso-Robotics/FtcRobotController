# Data model: Limelight rezero from bundled field maps

Units: field map frame in metres and radians (right-handed, origin at field centre). Our frame in mm and radians (`Position`). Package: `vision/apriltag` unless noted.

## FieldMap  (loaded once, immutable)

| Field | Type | Rule |
|---|---|---|
| `poses` | `TagPose[46][2]` indexed by tag id, then `UP`=0 / `DOWN`=1 | ids 30–45 MUST each have exactly 2 entries; other ids are null |
| `tagSizeMm` | double | MUST equal 82.55 (±0.01) for every fiducial |

- `static FieldMap tryLoad()`: reads `fieldmaps/biobuzz_{start,red_tipped,blue_tipped,both_tipped}.fmap` from the class loader, once (cached). Any violation returns null and sets `static String loadError` (file name + reason). The test OpMode treats null as fatal; match OpModes disable the rezero (FR-015).
- `TagPose[] candidates(int id)`: null for an unknown id.

## TagPose  (one candidate spot of one tag)

| Field | Type | Rule |
|---|---|---|
| `id` | int | 30–45 |
| `cellUp` | boolean | true = the higher of the tag's two poses (z ≈ 1.265 m) |
| `pos` | `double[3]` metres | from the transform's 4th column |
| `rot` | `double[3][3]` | from the transform's upper-left 3×3; columns = tag X (out of face), Y, Z axes in the field |

## TagFix  (one tag in one frame; the output of step A + chain)

| Field | Type | Meaning |
|---|---|---|
| `id` | int | tag id |
| `status` | enum `UP`, `DOWN`, `BETWEEN`, `UNKNOWN_ID` | chosen candidate by **tag height** (`tagHeightMm` vs candidate `pos.z`, ±`TAG_HEIGHT_TOLERANCE_MM`). `BETWEEN` = neither (research R4 step 1) |
| `tagHeightMm` | double | tag height from levelled `t` + `CAM_PITCH_DEG` + `CAM_HEIGHT_MM` |
| `ours` | boolean | the tag belongs to our alliance's Hive (votes on Hive state) |
| `distM` | double | |t| camera→tag distance |
| `camZMm` | double | camera height from `p` and the chosen pose: **sanity readout only, never a gate** (≈ 384) |
| `camPitchDeg` | double | approximate camera pitch implied (sanity: ≈ 35) |
| `camInField` | `Position` (ours) | step A output |
| `robotInField` | `Position` (ours) | chain output (`p`-based, single tag); null unless UP/DOWN. Its θ feeds the window; its x/y is logged as `visXp/visYp` |
| `tagFieldXY` | `double[2]` (ours, mm) | chosen candidate's field x/y |
| `tagInRobotXY` | `double[2]` (mm) | levelled `t` through `cam → turret → robot` (no heading); for the R4b x/y |
| `turretRad` | double | commanded turret angle used |

## VisionWindow  (ring buffer, no allocation per frame)

| Field | Type | Rule |
|---|---|---|
| `theta` | `double[64]` | chain heading of one sample |
| `tagFieldX, tagFieldY, tagInRobotX, tagInRobotY` | `double[64]` | for the R4b x/y (`tagField − R(θ_median)·tagInRobot`) |
| `xp, yp` | `double[64]` | single-pass `p`-based x/y (logged only) |
| `nanos` | `long[64]` | frame time |
| `count` | int | ≤ 64 |

- `add(TagFix, nanos)`: the caller adds only when the turret **and robot** were still for that frame; any robot motion calls `clear()` (FR-008).
- `VisionPose median(nowNanos)`: uses samples ≤ `REZERO_WINDOW_MS` (1000) old.
- `clear()`

## VisionPose  (what the window says right now)

| Field | Type | Meaning |
|---|---|---|
| `pose` | `Position` | θ = median of wrapped differences to newest; then x, y = medians of `tagField − R(θ)·tagInRobot` (R4b) |
| `poseP` | `Position` | single-pass `p`-based medians, logged for comparison |
| `poseOdoHeading` | `Position` | x, y medians of `tagField − R(θ_odometry)·tagInRobot`, θ = odometry's. Written whenever the vision heading is not applied |
| `samples` | int | samples in the window |
| `spreadMm`, `spreadDeg` | double | largest sample distance / angle from the median |

## RezeroResult  (one request)

| Field | Type | Meaning |
|---|---|---|
| `applied` | boolean | |
| `reason` | enum `OK`, `NO_FIELD_MAP`, `ROBOT_MOVING`, `TURRET_MOVING`, `FEW_SAMPLES`, `TAGS_DISAGREE` | first failing gate, in this order |
| `heading` | enum `APPLIED`, `TOO_BIG`, `OFF_AFTER_SHOT` | why θ was or wasn't written |
| `from`, `to` | `Position` | odometry before, pose written |
| `rewrites` | int | 0 or 1 (race recheck) |

- `static RezeroResult decide(VisionPose v, Position odometry, double speedMmPerS, double turnDegPerS, boolean turretMoving, boolean allowHeading)`: pure and laptop-tested. The action applies it.

## Config (in `AprilTagConfig`)

| Constant | Value | Note |
|---|---|---|
| `CAM_HEIGHT_MM` | 384.12 | existing, measured |
| `CAM_PITCH_DEG` | 35 | existing |
| `TAG_HEIGHT_TOLERANCE_MM` | 120 | existing; still the tag-height band for UP/DOWN |
| `AXES_TARGET_TO_TAG` | `{{0,0,-1},{1,0,0},{0,-1,0}}` | new; rows = tag X, Y, Z in target axes. Unverified (research R4) |
| `REZERO_WINDOW_MS` | 1000 | new |
| `REZERO_MIN_SAMPLES` | 6 | new |
| `REZERO_MAX_SPREAD_MM` / `_DEG` | 50 / 3 | new (replaces `MAX_TAG_SPREAD_MM` 150) |
| `REZERO_MAX_SPEED_MM_S` / `REZERO_MAX_TURN_DEG_S` | 20 / 5 | new |
| `MAX_HEADING_FIX_DEG` | 5 | existing, **lowered from 20** (TODO-measure; drift ~2.5°, R7) |
| `cellTagHeightMm(boolean up)` | method | kept: z part of the CAD formula, used by the Hive vote (R8); `FieldMapTest` checks fmaps agree ±1 mm |
| `REZERO_HEADING_AFTER_SHOT` | false | new; replaces `REZERO_HEADING` |
| removed (after the robot run, T027) | `tagFieldXYZ` (x/y part), `HEADING_MIN_BASELINE_MM`, `MAX_FIX_AGE_MS`, `MAX_TAG_SPREAD_MM`, `REZERO_HEADING`, `HIVE_WINDOW_MIN_FIXES` | once no callers remain |

## State flow

```
 frame ─► TagFix[] ─► (turret AND robot still?) ─yes─► VisionWindow.add   ─no (robot moved)─► VisionWindow.clear
                    └─► our tags' UP/DOWN/BETWEEN ─► existing Hive vote window (unchanged)
 request ─► VisionWindow.median ─► RezeroResult.decide ─► applied? write pose ─► next loop recheck (≤1 rewrite)
```
