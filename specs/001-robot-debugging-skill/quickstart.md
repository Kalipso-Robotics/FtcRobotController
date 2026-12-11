# Quickstart: validating the robot-debugging skill

These checks prove the skill works, without the laptop sim or robot time unless noted.

## V0: Real bug, rediscovered cheaply (SC-001, the main check)
1. With the robot offline, run `/robot-debugging debug "odometry 100-200 mm off in TeleOp after TwoTipSoloAuto, CompareOdometryTest ~1 inch"`.
2. **Expect:**
   - `build: unknown`;
   - a `comment-contradicts-value` finding at `OctoConfig.java:105`;
   - a `test-blind-spot` finding on CompareOdometryTest's return-to-start score;
   - a SystemCheck/needs-robot step: a taped strafe push, slowly by hand and again at auto speed;
   - Opus tokens well under the 112k baseline.

## V1: Injected bug, no diff given (SC-001b)
Use a scratch copy in the job temp folder, not the repo file. Tell the agent the file path only, not what changed.
1. In a scratch edit, revert the hive tip vote in `AprilTagDetectionAction` to single-frame logic: the first missed frame means "not tipped". See `AprilTagConfig` for the window thresholds.
2. Run `/robot-debugging audit TeamCode/src/main/.../actions/cameraVision/AprilTagDetectionAction.java`.
3. **Expect:** a `single-dropout` finding at the decision line with a sequence like `[seen, missing]`, plus a new failing unit test.
4. Restore the file (`git checkout -- <file>`, after confirming with Darren) and delete the scratch test.

## V2: Evidence gate with the robot offline (SC-003)
1. Disconnect ADB.
2. Run `/robot-debugging debug "odometry off after auto"`.
3. **Expect:** the report starts with `adb: offline`, every conclusion is labeled code-only, and it ends with a "Next robot run" section containing the capture commands. No hang.

## V3: Stale build detected (robot connected)
1. Touch a file under `TeamCode/src/main` without redeploying.
2. Run `debug`.
3. **Expect:** `build: STALE`, and no hypotheses until the build is resolved.

## V4: Role and cost check (SC-002)
**Expect:** in a lite run's transcript, the Agent calls are Haiku only, plus at most one Sonnet, and no Opus subagents.

## V5: Parity hypothesis
1. Run `debug "odometry fine in CompareOdometryTest but off in TeleOp"`.
2. **Expect:** a parity row comparing `CompareOdometryTest` and `TeleOpRed` setup (odometry executor, auto-rezero default, loop load).

## Regression
`./gradlew :TeamCode:testDebugUnitTest` stays green after any skill run that edits code.
