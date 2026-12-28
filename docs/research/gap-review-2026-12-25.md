# Research review: where the robot code can improve, and what to tell judges (2026-12-25)

What this compares: the code on 2026-12-25 against WPILib docs and source, Tyler Veness's *Controls Engineering in FRC*,
published robotics papers, and team 6328's public code. Paths are under `.../teamcode/kalipsorobotics/`.

- **Tested on logs** means replayed on a laptop from our own robot logs. Nothing here has run on the robot yet.
- **Idea** means a source supports it, but we have no data for our robot yet.

No robot code was changed.

## Ranked list

| # | Change | Evidence | Work | Robot time |
|---|---|---|---|---|
| 1 | Fix the drive system identification fit | Tested on logs: 132 mm error to 19 mm | Small | Retune the follower, 1 session |
| 2 | Make shoot-on-the-move's flight-time loop always settle | Tested by calculation | Small | None to fix; then tune K |
| 3 | Judge every fit by predicting runs it has not seen | Tested on logs | Small | None |
| 4 | Fit camera and turret geometry from tag data | Idea; earlier data shows about 5 deg of direction error | Medium | Short, parked |
| 5 | Timestamp tag frames when the photo was taken | Log timing, about 115 ms late | Small | Short |
| 6 | Filter flywheel speed with the motor model | Tested on logs: modest | Small | Short |
| 7 | Weight tag corrections by measured noise instead of overwriting | Idea | Medium | Logged laps |
| 8 | One path follower for all autos | Code reading | Medium | Retest each auto |

## 1. The drive fit looks perfect and predicts badly

![Predicted and measured distance](drive-sysid-check.png)

**Today.** `navigation/FeedforwardFit.java` fits `power = kS*sign(v) + kV*v + kA*a`. The acceleration `a` comes from
bending a curve through only 50 ms of odometry on each side (`DriveSysIdTuner.HALF_WINDOW_MS`), so it is very noisy. Noise
in an input column makes least squares shrink that column's constant, so kA came out about 4 times too small, and kS grew to
make up for it. Those constants are live in `navigation/archive/PurePursuitConfig.java:25-34`, which most BIOBUZZ autos use.

**What the source says.** WPILib's SysId code avoids this trap: "OLS performs best with the noisiest variable as the
dependent variable, so we regress acceleration in terms of the other variables."
([FeedforwardAnalysis.cpp](https://github.com/wpilibsuite/allwpilib/blob/main/tools/sysid/src/main/native/cpp/analysis/FeedforwardAnalysis.cpp))
Our own flywheel tuner also avoids it, by adding up power over time instead of differentiating speed.

**Our data** (2026-12-24, 16 runs: fit on runs 1-8, then predict distance in runs 9-16 from motor power alone):

| Fit | kS | kV | kA | Error on unseen runs |
|---|---|---|---|---|
| In the code now | 0.202 | 0.000328 | 0.000032 | 132 mm |
| Same code, 50 ms window | 0.201 | 0.000327 | 0.000035 | 130 mm |
| Same code, 100 ms window | 0.087 | 0.000359 | 0.000128 | 22 mm |
| Same code, 150 ms window | 0.068 | 0.000363 | 0.000145 | 19 mm |

- Fitting on runs 9-16 and predicting 1-8 gives the same picture (126 mm to 20 mm).
- On a separate four-run session the same day, the live constants miss by 133 mm and a 150 ms fit by 17 mm.
- The 19:34 session was left out: odometry read 0 mm throughout, even at 0.7 power.
- A second method, WPILib's (acceleration as the output), gave nearly the same constants: 0.068 / 0.000355 / 0.000147.

**Why R² did not warn us.** The tuner shows R² = 0.990. Mixing forward and backward runs makes almost any line look good;
within forward runs alone it is 0.87.

**Smallest change.** Set `HALF_WINDOW_MS` to 150 and re-run the fit on the existing CSVs. Better: use the flywheel tuner's
add-up-the-power method, which needs no window.

**Fix at the same time: voltage.** The fit uses raw power at about 12.7 V, but the follower multiplies by 12 / battery
voltage (`AdaptivePurePursuitAction.java:493-497`). So at 12.7 V it delivers about 94% of the power that was fitted. Fit
`power * voltage / 12` instead; voltage is already in the raw CSV. The comment at `DriveSysIdTuner.java:59` that the drive
code does not correct for voltage is out of date.

**Risks.** Do not just paste the new numbers in before a match.
- `K_P` was tuned around the old constants and will need another look.
- The new kS is lower than the power it takes to start moving from rest, so slow final approaches could stall.
- `MAX_ACCELERATION = 4500` is probably not reachable at higher speeds with the new kA.

**Prove it.** Same auto before and after: average gap between planned and measured speed, end position error, and time.

**Story.** "Our fit scored 0.99, so we trusted it. Then we asked it to predict drives it had never seen and it missed by
13 cm. Noise in acceleration was fooling the math. We fixed the method and the miss dropped to 2 cm."

Reproduce: `python3 docs/research/drive_sysid_check.py <DriveSysIdTunerRaw csv>`

## 2. Shoot-on-the-move does not always settle

**Today.** `modules/shooter/SOTM.java:145-150` repeats "distance gives flight time gives distance" 6 times. That settles
only if flight time changes slowly with distance. The current column goes 400, 670, 570, 530, 530, 700, 770 ms, with two
steep jumps (826-1100 mm and 1572-1772 mm).

**Calculated** over distances 0.9-2.2 m and every driving direction:

| Robot speed | Cases still changing by over 10 ms after 6 passes | Worst |
|---|---|---|
| 0.5 m/s | 0% | 7 ms |
| 1.0 m/s | 7% | 138 ms, about 140 mm of aim |
| 1.5 m/s | 9% | 270 ms, about 400 mm of aim |

A straight line through the same rows settles in every case, up to 2 m/s. The docs say 3-4 passes is enough; for these rows
it is not.

**Smallest change.** Keep every hand-entered row. Re-measure flight times on video, starting with the 826 mm row: it says
400 ms while the video note above the table says 649 ms at 851 mm. Until then, SOTM alone can use a line fitted to the column.
Add a unit test that sweeps speed and distance.

**Then split K.** `K` currently covers both release delay (a fixed time) and air drag (grows with distance), so no single
value is right at all ranges. 6328 predicts the robot's pose a fixed 30 ms ahead, including rotation, and handles drag
separately ([LaunchCalculator.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/main/src/main/java/org/littletonrobotics/frc2026/subsystems/launcher/LaunchCalculator.java)).
Measure our own delay on slow-motion video; do not copy their numbers.

**Story.** "We replaced one fudge factor with two physical numbers we can each measure."

## 3. Judge every fit by prediction

Checking a model on "a fresh data set, one that was not used for estimating the model" is the standard rule in system
identification ([Ljung](https://www.diva-portal.org/smash/get/diva2:316967/FULLTEXT01.pdf), section 8). `BeamSysId` already
does it, by leaving one trial out. The drive tuner does not.

**Smallest change.** Have `DriveSysIdTuner` print the error on held-out runs, not just R². This would have caught item 1.

**Story.** One rule across drive, flywheel and ball counter: "we never grade a model on the data it learned from." It answers
the judges' question "How did your team measure reliability?" directly.

## 4. Find the camera and turret geometry from data

**Today.** Camera position is measured by hand or CAD, and the turret has no encoder, so its angle is only what we commanded.
Earlier tests found the vision heading about 5 deg different depending on which way the turret last turned.

**What the source says.** Censi and others estimate odometry and sensor mounting together from driving logs, with no outside
measuring equipment ([Censi et al. 2013](http://www.diag.uniroma1.it/~labrob/pub/papers/TRO13.pdf)). Their robot is a
different drive type, so borrow the method, not the formulas.

**Smallest change.** Always finish turret moves from the same side, and see if the error becomes one constant. Then fit
camera height, pitch, yaw, turret zero and turret slack to parked tag logs.

**Prove it.** Park on taped spots left out of the fit; compare error before and after, for each turning direction. Skip it if
the slack is not repeatable: that needs a mechanical fix.

**Story.** "The turret has no encoder, so we used the field's AprilTags to measure it."

## 5. Tag frames are treated as if they just happened

**Today.** `HiveStateDetectionAction.java:501-505` checks whether the robot is still, and stamps the frame, when it is
processed. December 11 logs put that about 115 ms after the photo; the class comment says about 40 ms. A photo taken while
still rolling can count as parked.

**What the source says.** WPILib looks up where odometry was at capture time, corrects there, and replays the motion since
([PoseEstimator](https://github.com/wpilibsuite/allwpilib/blob/v2025.3.2/wpimath/src/main/java/edu/wpi/first/math/estimator/PoseEstimator.java)).
Our `PositionHistory` can already do the lookup, and ball tracking uses it. Tags do not.

**Smallest change.** Use the capture time for the stillness check and the pose lookup. About 10 lines.

**Prove it.** Drive past the tags and plot (vision minus odometry) against speed. The slope is the leftover delay: about
0.11 s now, near 0 after.

## 6. Flywheel: predict with the motor model, correct with the encoder

**Today.** The speed reading moves in 0.714 RPS steps, and kP is 0.288, so one encoder step changes motor power by about 0.2.
In steady running on the December 23 log, over a third of loops changed power by more than 0.1.

**What the source says.** WPILib's flywheel example uses a Kalman filter to smooth encoder speed "without lag", by also using
the voltage it applied
([walkthrough](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-flywheel-walkthrough.html)).

**Our data** (December 23, before the flywheel weights): two separate replays cut steady speed error by about 15-35%
depending on filter strength, and removed the lag while speeding up. Counting encoder ticks ourselves was worse than the
hub's reading, because our loop timing jitters.

**Limits.** A heavy flywheel barely notices the power jitter, so this may not score more balls. A strong filter would also
notice ball dips later. Try it after items 1-5.

## 7. Weight vision by how noisy it is

**Today.** A re-zero either replaces the pose or is skipped, using hand-set limits.

**What the source says.** WPILib blends each axis by comparing odometry noise with vision noise. 6328 sets vision noise from
distance and tag count: `0.01 * distance^1.2 / tags^2`.

**Smallest change.** Measure our tag noise against distance from logs, then blend. Do items 4 and 5 first: averaging does not
remove a constant error.

## 8. One path follower

Most BIOBUZZ autos use `AdaptivePurePursuitAction`; `TwoTipSoloAuto` also uses the old `PurePursuitAction`;
`AdaptiveBranchingSoloAuto` and `RigidThreeTipAutoSpeedTest` use the newer `pursuit/`. There are two sets of drive
constants, fitted two different ways. `pursuit/` is the best designed: it works in volts, limits cornering by grip, and never
plans more acceleration than the battery allows. Its constants also predict better than the live ones, though not as well as
the refit. Move autos over one at a time, after item 1 gives one trusted set of constants.

## Bugs found on the way

| Where | Problem |
|---|---|
| `decode/TeleOpRed.java:161-162` | Odometry is created at (0,0,0) before the corner start is applied, so TeleOp without an auto starts in the wrong place. Already in the December 19 investigation; still there. |
| `configs/AprilTagConfig.java:135` | `REZERO_HEADING = false` is never read. TeleOp's Limelight re-zero still writes heading if it is within the limit. |
| `math/Path.java:105` | Compares headings without wrapping, so a waypoint near 180 deg may never count as reached. Old follower only. |
| `HiveStateDetectionAction.java:63` | Comment says about 40 ms camera delay; logs say about 115 ms. |
| `robot-logs/.../LUTRows_2026_12_24__20_*` | The time-of-flight column says 1772 ms. Do not paste those rows without fixing it. |

## Good stories we already have

Strongest first. These need a figure and a paragraph, not more code.

1. **Flywheel tuner.** Finds the motor model itself, measures the hub's delay, then runs old against new gains and gives a
   verdict. In the December 23 run, spin-up took 1354 ms against a physical limit of 1334 ms.
2. **Ball counter.** A Bayes filter that combines beam breaks with motor speed, tuned by leaving trials out.
3. **Pickup planner.** `cvv2/PickupRoutePlanner.java` finds the best order to collect balls exactly, using Held-Karp dynamic
   programming, and still makes it to the shooting spot in time.
4. **Odometry calibration.** Gives confidence intervals and only says to change a number when the data supports it.
5. **Turret aim fit.** Tests three explanations for an aiming error and picks the one the data supports.
6. **Simulator.** Runs the real auto code against a physics engine.

## What the judges ask

From the [2026-27 awards section](https://ftc-resources.firstinspires.org/ftc/game/manual-06) (TU06 copy; check for a newer
one) and the [judging question bank](https://ftc-resources.firstinspires.org/ftc/archive/2027/event/question-bank).

| Question or criterion | Best answer |
|---|---|
| Control Award, required: outside feedback that improves performance | Flywheel tuner, ball counter, tag re-zero |
| Control Award, encouraged: explain how reliable it is | Item 3: errors on unseen runs |
| Control Award, encouraged: what you learned | Item 1: the 0.99 that was wrong |
| "How does your robot know where it is on the field?" | Dead wheels, IMU and tags; items 4 and 5 |
| "Measure and control the speed of the motors?" | Flywheel tuner; item 1 |
| "Biggest obstacle or failure?" | Item 1 |
| Think Award: math used to make decisions | Item 1's figure, pickup planner |

## Looked at and rejected

- **LQR for the flywheel:** with one speed to control, it turns into the P gain we already have.
- **Bang-bang control:** spin-up is already within 20 ms of the limit, and WPILib warns that loop delay makes it oscillate.
- **Bayesian optimization for gains:** kP from 0.085 to 0.285 scored nearly the same, so there is little to find.
- **Model predictive control, full TOPP-RA:** the two-pass speed profile already gets most of the benefit.
- **Full Kalman filter for pose, factor graphs:** a blend per axis is enough, and factor graphs need a new native library.
- **Drag and spin model of the ball:** we have no measurements for this ball; the hand-made table is better evidence.

## Sources

**Read, in the relevant parts:** WPILib system identification, flywheel tuning, bang-bang and state-space pages;
WPILib `FeedforwardAnalysis.cpp` and `PoseEstimator.java`; [Veness](https://file.tavsys.net/control/controls-engineering-in-frc.pdf);
Ljung; Censi et al.; [Borenstein and Feng, UMBmark](https://johnloomis.org/ece445/topics/odometry/borenstein/paper58.pdf) and
[gyrodometry](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated2/borenstien_gyro.pdf);
[Olson, AprilTag](https://april.eecs.umich.edu/media/pdfs/olson2011tags.pdf);
[Särkkä](https://users.aalto.fi/~ssarkka/pub/cup_book_online_20131111.pdf) (smoother section); Coulter, pure pursuit;
[Regulated Pure Pursuit](https://arxiv.org/abs/2305.20026); [Road Runner](https://rr.brott.dev/docs/v1-0/tuning/);
[Pedro Pathing](https://pedropathing.com/docs/pathing/tuning/foresight);
[Limelight MegaTag2](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2);
PhotonVision; 6328's 2025 and 2026 code.

**Abstract or introduction only:** [TOPP-RA](https://arxiv.org/abs/1707.07239),
[Marco et al.](https://arxiv.org/abs/1605.01950), [Berkenkamp et al.](https://arxiv.org/abs/1509.01066), Forster et al.,
[Collins and Bartoli](https://encov.ip.uca.fr/publications/pubfiles/2014_Collins_etal_IJCV_plane.pdf).

**Not found or not opened:** team 254's shooting material, mecanum slip papers, backlash compensation, aerodynamics of this
game's balls.
