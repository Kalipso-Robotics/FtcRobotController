# RedSmartSoloAuto: every point in order (all balls go in, Cell A stays up)

Units mm, headings degrees. Red frame: (0,0) top-left, +x right, +y down. Field 3606.8 square.
"PLANNED" = PathPlanning picks the corner points at runtime around the Hive, flowers and midline (x < ~1560), so the corners
between the listed points are not fixed; only the listed start and end are.

Cell A aim point (all shots): (1456.92, 2114.93)
Shoot spot (Cell A up): (300, 2949, 102.6)

| # | Point (x, y, heading) | Action here |
|---|---|---|
| 0 | START (973, 3303, -90) | Wait out the start delay. Turret aligns, shooter spins up. Intake pivots go down. |
| 1 | START (973, 3303, -90) | PRELOAD SHOT: PushBall at Cell A. Shooter stops. No driving. |
| | **TRIP 1: GARDEN** | |
| 2 | (289, 2949, 102.6) | PLANNED drive from START to the garden entry. |
| 3 | (289, 2949, 102.6) | Intake turns on (2 s style full intake). |
| 4 | (188, 3309, 90) | Sweep, step 1: drive along the garden wall, intake running. |
| 5 | (289, 2949, 102.6) | Sweep, step 2: back to the entry, intake running. |
| 6 | (188, 3309, 90) | Sweep, step 3: end of sweep. Intake stops. |
| 7 | (300, 2949, 102.6) | Drive to SHOOT spot. Shooter spins up, turret aligns. |
| 8 | (300, 2949, 102.6) | SHOOT: PushBall at Cell A, then shooter stops. |
| | **TRIP 2: FLOWER A (flower at 1200.15, 63.5)** | |
| 9 | (1200.15, 593.5, 90) | PLANNED drive from the shoot spot to the flower setup point. |
| 10 | (1200.15, 318.5, 90) | FullFlowerAction drives in 275 mm toward -y (flower is behind the robot), intakes for 2500 ms. |
| 11 | (1200.15, 463.5, 90) | Back out to the flower exit point. Flower done. |
| 12 | (300, 2949, 102.6) | Drive to SHOOT spot. Shooter spins up, turret aligns. |
| 13 | (300, 2949, 102.6) | SHOOT at Cell A, shooter stops. |
| | **TRIP 3: FLOWER (same spot as trip 2 in the current code, TODO in DecisionRoundTripAction)** | |
| 14 | (1200.15, 593.5, 90) | PLANNED drive to the flower setup point. |
| 15 | (1200.15, 318.5, 90) | Drive in 275 mm, intake 2500 ms. |
| 16 | (1200.15, 463.5, 90) | Back out. |
| 17 | (300, 2949, 102.6) | Drive to SHOOT spot. |
| 18 | (300, 2949, 102.6) | SHOOT at Cell A, shooter stops. |
| | **PARK** | |
| 19 | (392, 1371, 90) | PLANNED drive from wherever the robot is. Shooter, intake, turret off. Happens at 27 s (3 s left), or as soon as no place has balls. |

Notes
- Trip 3 normally will not finish before 27 s, so the real run usually parks after trip 2 or part-way through trip 3 (force park cancels whatever is running).
- Real code would only go on a 3rd trip with the place counts: FLOWER_1, FLOWER_2, GARDEN all start at 1 ball-set each, tip zones 0. With A staying up nothing tips, so tip zones never get balls.
- Drive timeouts: garden/flower setup 4.5 s, go to shoot 4 s, sweep 3 s, park 3 s.
- Source files: RedSmartSoloAuto, DecisionRoundTripAction, IntakeDecisionAction, ShootDecisionAction, FullFlowerAction (PUSH_IN_MM 275), TwoTipSoloAuto (flower offsets 530 / 400).
