# RedSmartSoloAuto: points (all-balls-go-in scenario)

Units: mm. Field = 3606.8 x 3606.8. Red frame: (0,0) top-left, +x right, +y down (field top view from the manual).
Headings in degrees (code stores radians). Source: RedSmartSoloAuto, DecisionRoundTripAction, IntakeDecisionAction,
ShootDecisionAction, ShooterConfig, FieldConfig.

## Scenario
Every shot goes in and Cell A stays UP the whole match (the Hive never tips), so we always shoot from the
Cell-A spot. Sure places first (Garden, Flowers), tip zones never used. Route is picked by the shortest 2-trip lookahead.

## Order of the match
1. START (973, 3303) heading -90. Shoot preload from here at Cell A target.
2. Trip 1: Garden  -> shoot spot
3. Trip 2: Flower  -> shoot spot
4. Trip 3: Flower  -> shoot spot (only if time; code currently drives the SAME flower spot for both flower trips, a TODO)
5. Park at (392, 1371) heading 90. Forced at 27 s (3 s left of 30 s) or when nothing is left.

## Points
| Name | x | y | heading | Note |
|---|---|---|---|---|
| START | 973 | 3303 | -90 | |
| SHOOT spot (Cell A up) | 300 | 2949 | 102.6 | every shot after the preload |
| TARGET Cell A (aim) | 1456.92 | 2114.93 | | shooter aims here |
| TARGET Cell B (not used here) | 1456.92 | 1504.55 | | |
| Garden entry | 289 | 2949 | 102.6 | intake on after arriving |
| Garden sweep | 188,3309 (h90) -> 289,2949 (h102.6) -> 188,3309 (h90) | | | exact line, intake running, then stop intake |
| Garden point (distance calc only) | 220 | 3531.8 | | |
| Flower intake setup | 1200.15 | 593.5 | 90 | planned drive here, then drive in 275 mm toward -y, intake 2500 ms |
| Flower exit | 1200.15 | 463.5 | 90 | |
| Flower A center (obstacle) | 1200.15 | 63.5 | | |
| Flower B center (obstacle) | 63.5 | 2400.3 | | |
| PARK | 392 | 1371 | 90 | |

(For comparison, if Cell B were up: shoot spot (1037, 397, 289.1), aim (1456.92, 1504.55).)

## Obstacles for the planned drives
- Hive footprint (center of field): x 1175.3 to 2431.5, y 1308.8 to 2298.0. Two legs at the x ends; nothing may pass under a tipping Hive.
- Flowers: 127 x 127 square at each flower center above.
- Midline: x = 1803.4. Red robot must stay at x < 1803.4 minus (168.5 half-width + 75 margin) = about 1560.
- Buffer around flowers 262.5; around Hive legs 200.
- Robot is 337 mm wide.

## Timing
- Auto length 30 s, force park at 27 s.
- Flower intake 2500 ms; shoot = spin up, turret align, PushBall.
- Drive timeouts: flower setup 4.5 s, garden 4.5 s, go to shoot 4 s, garden sweep 3 s, park 3 s.

## Route chosen by the code (computed by hand from the lookahead rule)
Cell A up: GARDEN, then the (1200,63.5) flower, then the (63.5,2400) flower.
Cell B up: the (63.5,2400) flower, then the (1200,63.5) flower, then GARDEN.
