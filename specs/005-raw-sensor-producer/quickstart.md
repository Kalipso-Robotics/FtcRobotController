# Quickstart: Raw Sensor Producer

## Desk (Claude, before hand-off)

1. Compile: `./gradlew :TeamCode:compileDebugJavaWithJavac`
2. New tests: `./gradlew :TeamCode:testDebugUnitTest --tests '*.kalipsorobotics.localization.RawSensorsFromBoardTest'`. All pass.
3. Spec 004 tests still pass: `--tests '*.kalipsorobotics.utilities.SharedDataRawSensorsTest'`.
4. Full non-sim run (same command as spec 004's baseline). Only the 22 known failures appear (SC-005).
5. Producer gate from spec 006: `grep -rn "SharedData.setPodCounts\|SharedData.setOctoImu" TeamCode/src/main` finds `OctoQuadOdo` (SC-002).
6. Diff review: no change to the pose-math lines in `OctoQuadOdo.updateAll` (SC-006).

## Robot (Darren)

1. **Baseline:** `OctoQuadSharedDataTest` was `@Disabled` in the build on the robot (this change re-enables it), so a pre-change run is only possible if an old `OctoQuadSharedData` CSV with a `tick_read_ms` column is still on the robot. If one is, its median is the baseline. If not, skip this step; SC-003 is then judged on the step 2 number alone.
2. Deploy the change and repeat the same drive.
   - Pass: median `tick_read_ms` is no more than 2 ms above the baseline, or, with no baseline, you're happy with the number given the loop time (SC-003).
   - Pass: `raw_seq` equals `pod_seq` on every row (the OpMode re-reads until they match), and from first to last row the rise in `raw_seq` equals the rise in the tick count plus the rise in the unhealthy counter, within ±2 (SC-004).
3. Optional: set `PUBLISH_HUB_IMU = true` in Dashboard and repeat step 2 to see the hub read's cost.
