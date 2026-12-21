# Contract: LimelightTagPoseTest screen, buttons and log lines

The screen and the logs use the same names. Read the screen top to bottom; each block answers one question.

## Buttons (gamepad 1 only)

| Button | Does |
|---|---|
| A | rezero (same code as TeleOp / ShootAll, `allowHeading = true`) |
| B | turret auto-aim on/off (on at start) |
| LB / RB | turret −10° / +10°, turns auto-aim off |
| Y | clear the vision window |
| INIT: LB / RB | BLUE / RED. The start pose is always the near corner (278, 188, 0) |

## Screen

```
 LIMELIGHT REZERO  RED   turret AUTO +12.0° still   robot still          ← can it rezero right now?
 ── RESULT ──────────────────────────────────────────────────────
 odometry   x 1402  y 3088  θ  0.8°
 vision     x 1398  y 3101  θ  1.9°   4 tags · 11 frames · 38 samples
 vision@odoθ x 1395  y 3105   (x/y with odometry's heading)          ← what x/y-only rezero writes
 error      dx −4   dy +13  dθ +1.1°   PASS (<30 mm, <2°)                ← is vision right?
 ── SANITY (should match the robot) ─────────────────────────────
 camera height  386 mm  (384 ±40)  ✓   camera pitch 34.6° (35 ±3) ✓     ← axes / fmap OK?
 spread         22 mm · 1.4°  (<50 mm, <3°) ✓                            ← tags agree?
 solve          0.21 ms/frame                                             ← fast enough?
 ── PER TAG (this frame) ────────────────────────────────────────
 id  pose  dist   tag h  cam z  robot x    y     θ     vs median
 34  UP    1.21m  1259   385    1401    3095   1.7°   +3 mm  −0.2°
 31  BETW  1.40m  1080   —      —                                                ← which tag is odd?
 ── A rezero · B auto-aim · LB/RB turret ∓10° · Y clear ──
 last rezero: APPLIED x/y/θ  moved 14 mm 1.1°
          or: SKIPPED robotMoving (34 mm/s)
```

- "no tags": shown in RESULT when the window is empty. "waiting: robot moving" when the window was just cleared.
- Field maps missing → the OpMode stops at INIT with `FieldMap.loadError` (e.g. "fieldmaps/biobuzz_start.fmap missing: full install needed").
- `visXo/visYo` = x/y worked out with odometry's heading. A rezero writes this x/y whenever the vision heading is not applied (TOO_BIG, or after a shot), so a wrong vision heading never moves x/y.
- `visXp/visYp` = the single-pass, `p`-based x/y (research R4b), logged to compare with `visX/visY`. If they agree within 30 mm over a run, the simpler single pass is enough.
- PASS/FAIL thresholds: 30 mm (either axis), 2°.
- Sanity marks: ✓ within tolerance, ✗ outside. The tolerance is shown in brackets.

## Log lines (`KLog_<tag>`, `key=value`, US locale, one line each)

```
Vision_Tag    id=34 ours=1 pose=UP dist=1.21 tagH=1259 camZ=385 camPitch=34.6 camX=… camY=… camDeg=… robotX=1401 robotY=3095 robotDeg=1.7 errPct=(+0.2%,-1.0%,+1.4%) turretDeg=12.0 frame=812
Vision_Frame  frame=812 tags=4 used=3 between=1 turretStill=1 robotStill=1 samples=38 visX=1398 visY=3101 visDeg=1.9 visXp=1391 visYp=3122 visXo=1395 visYo=3105 spreadMm=22 spreadDeg=1.4 odoX=1402 odoY=3088 odoDeg=0.8 solveUs=210
Vision_Rezero source=test|teleop|shootAll result=APPLIED|SKIPPED reason=OK|noFieldMap|robotMoving|turretMoving|fewSamples|tagsDisagree heading=APPLIED|TOO_BIG|OFF_AFTER_SHOT fromX= fromY= fromDeg= toX= toY= toDeg= rewrites=0
```

- All three are logged only while `KLog` debug is on. Every `KLog` level is turned off when debug is off, which the team chose on 2026-12-12, so matches log nothing. `LimelightTagPoseTest` turns debug on. To see `Vision_Rezero` in TeleOp, turn on `KLog` debug for that run.

- `errPct` is that tag's robot pose minus odometry, as % of the camera-to-tag distance (heading as 100·tan(dθ)). It keeps the percent-delta view from the earlier test (`pctOfRange`).

Rebuild a run with: `adb logcat -d | grep KLog_Vision_`
