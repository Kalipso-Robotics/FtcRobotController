# Quickstart: validating Calibrate Odometry Pods

## Desk (no robot)

1. **Compile:** `./gradlew :TeamCode:compileDebugJavaWithJavac -q` succeeds.
2. **New unit tests:** `./gradlew :TeamCode:testDebugUnitTest --tests '*.kalipsorobotics.calibration.*'`. All pass, covering:
   - every User Story 1 button scenario, including repeated A in each state (SC-001);
   - clean synthetic pushes and spins recovering the known constants within 0.01% (SC-002);
   - one trial per gate built to violate it, rejected with the right reason (SC-002);
   - unwrapping across many turns, and rejection on a data gap;
   - sign latches, correct and reversed;
   - statistics against hand-computed values, verdict boundaries, and summary line format.
3. **Nothing else broken:** run every non-sim package:

   ```
   ./gradlew :TeamCode:testDebugUnitTest --tests '*.kalipsorobotics.actions.*' --tests '*.kalipsorobotics.biobuzz.*' --tests '*.kalipsorobotics.calibration.*' --tests '*.kalipsorobotics.cvv2.*' --tests '*.kalipsorobotics.localization.*' --tests '*.kalipsorobotics.modules.*' --tests '*.kalipsorobotics.navigation.*' --tests '*.kalipsorobotics.test.*' --tests '*.kalipsorobotics.utilities.*' --tests '*.kalipsorobotics.vision.*'
   ```

   Expect only the 22 failures recorded in spec 004's baseline, and no new ones.
4. **Review:** `git diff --stat` shows only the new `calibration/` files, the new tests, and the new OpMode. The match path is untouched.

## Robot (Darren runs it; Claude never starts OpModes)

1. Deploy, run "Calibrate Odometry Pods", and keep the robot still through init.
2. Run SIGNS: all OK.
3. PUSH X: 3 or more trials of exactly 72 in (3 tile seams). Press A to accept the preset. PUSH Y: the same.
4. SPIN: 2 CW and 2 CCW, 10 turns each.
5. FLIP (after SPIN): 3 or more 180° turns ON THE FLOOR (never lifted), seated in a taped footprint outline or a field corner, alternating CW/CCW. The first clean flip should show an error of a few mm; repeated "check outline or offsets" rejections mean stop and report, don't paste.
6. Check SUMMARY (SC-004): each constant is KEEP, or CHANGE with an explanation. The session takes 20 minutes or less (SC-003).
7. `adb pull` the log file. Every ready value traces to its trials (SC-005).
7. Only after this run: the retirement task (US6) removes the old programs.
