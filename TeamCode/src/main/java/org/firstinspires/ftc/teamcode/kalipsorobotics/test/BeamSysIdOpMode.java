package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.stopper.CloseStopperAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakBlockCounter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakPairReader;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamSysId;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeLoadSampler;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * SysId for the ball-counting beam breaks: asks for a known number of balls, records the beams, and fits the counter
 * (BeamSysId) after every trial. Needs 4 balls. Does not drive or shoot, the stopper stays closed.
 *
 * GP1: HOLD RT = intake in, HOLD RB = reverse, let go = stop at once (hands are near the intake). Then answer:
 * A = it went as asked, B = it went wrong (empty the robot, do that group again), dpad up / down before A = how many really
 * went in, X = skip this group, dpad right = finish now.
 *
 * Watch the score and the "!" line: a wiring mistake shows after the first few trials. On the result page, press Y to use the
 * result until the app restarts, check the live counts with a few balls (A = zero), then paste the lines into BallCountConfig.
 * "Counter right" is the real test: the whole counter (beams, parked balls, motor speed) against the real number after every step.
 * Keep holding RT until it says LET GO (the gamepad also rumbles): then the motor speed is steady and recorded.
 * Everything is also in RobotLogs/BeamSysId_*.csv, with the motor speeds (event=motor).
 */
@TeleOp(name = "BeamSysId", group = "Test")
public class BeamSysIdOpMode extends KOpMode {
    static final int CAPACITY = 4;
    /** A step has enough data after this long at full speed, and this long after the last ball: the motor speed is steady then. */
    private static final double ENOUGH_HOLD_MS = 1500;
    private static final double ENOUGH_AFTER_BALL_MS = 1200;
    private static final double EMPTY_RUN_MS = 2000;
    /** Reverse at least this long to empty the robot: 0.8 s left a ball inside (2026-12-26). */
    private static final double REVERSE_RUN_MS = 2000;
    /** No answers this soon after the intake stops: balls are still rolling. */
    private static final double SETTLE_MS = 300;
    private static final int WARNINGS_SHOWN = 3;
    private static final int PROGRESS_BAR_LENGTH = 20;

    /** One recorded trial. A group is redone from its first step after a mistake. */
    static final class Step {
        final int group;
        final int front;
        final int back;
        final boolean isOut;

        Step(int group, int front, int back, boolean isOut) {
            this.group = group;
            this.front = front;
            this.back = back;
            this.isOut = isOut;
        }
    }

    private final List<Step> steps = buildSteps();
    private int index = 0; // steps.size() = result page
    private boolean isClearing = false; // empty the robot first, not recorded, then do steps[index]
    private int held = 0; // balls in the robot by the accepted trials
    private int real = 0; // balls that really went in this trial (dpad)
    private String lastStepText = ""; // what the last answer did
    private double ranMs = 0; // intake time in this trial
    private boolean isEnough = false; // this step has the data it needs
    private boolean isReversed = false; // RB in a trial with balls going in: the number is no longer known
    private double lastLoopMs = 0;
    private double lastMoveMs = 0;

    private final List<BeamSysId.Trial> trials = new ArrayList<>();
    private BeamSysId.Result result = null;
    private String fitError = null;
    private boolean isApplied = false;
    private IntakeLoadSampler loadSampler;
    private int counterRight = 0;
    private int counterSteps = 0;
    private int frontZero = 0;
    private int backZero = 0;

    private final Object lock = new Object(); // for lines and logFile: the reading thread writes both too
    private List<String> lines = new ArrayList<>();
    private KFileWriter logFile;
    private Intake intake;
    private Stopper stopper;

    /** Most useful first, so finishing early loses the least. */
    static List<Step> buildSteps() {
        int[] front = {1, 0};
        int[] back = {0, 1};
        List<Step> steps = new ArrayList<>();
        steps.add(new Step(0, 0, 0, false)); // empty speed
        addGroup(steps, front, front, front, front); // speed with 1, 2, 3, 4 balls
        addGroup(steps, back, back, back, back);
        addGroup(steps, new int[]{2, 0}, new int[]{2, 0}); // how long two touching balls block the beams
        addGroup(steps, new int[]{4, 0});
        addGroup(steps, front, back, front, back); // speed with balls from both sides
        addGroup(steps, new int[]{0, 2}, new int[]{0, 2});
        return steps;
    }

    /** Fills the robot with these {front, back} balls, one step each, then empties it. */
    private static void addGroup(List<Step> steps, int[]... fills) {
        int group = steps.get(steps.size() - 1).group + 1;
        for (int[] fill : fills) {
            steps.add(new Step(group, fill[0], fill[1], false));
        }
        steps.add(new Step(group, 0, 0, true));
    }

    /** What to do, with the ball's number, so two steps in a row never read the same. held = balls in the robot before it. */
    static String stepText(Step step, int held) {
        if (step.isOut) {
            return "REMOVE all " + balls(held) + ": hold RB until the robot is empty";
        }
        if (step.front > 0 && step.back > 0) {
            return "ADD " + balls(step.front) + " to the FRONT, then " + step.back + " to the BACK, in one RT hold";
        }
        int count = step.front + step.back;
        if (count == 0) {
            return "ADD nothing, robot EMPTY: hold RT 2 seconds";
        }
        String side = step.front > 0 ? "FRONT" : "BACK";
        return count == 1 ? "ADD ball " + (held + 1) + " of " + CAPACITY + " to the " + side + ": hold RT"
                : "ADD balls " + (held + 1) + "-" + (held + count) + " of " + CAPACITY + ", TOUCHING, to the " + side + ": one RT hold";
    }

    private static String balls(int count) {
        return count + (count == 1 ? " ball" : " balls");
    }

    /** Like [###-------] 9 of 24 steps done */
    static String progressText(int done, int total) {
        StringBuilder bar = new StringBuilder("[");
        for (int i = 0; i < PROGRESS_BAR_LENGTH; i++) {
            bar.append(i < done * PROGRESS_BAR_LENGTH / total ? '#' : '-');
        }
        return bar.append("] ").append(done).append(" of ").append(total).append(" steps done").toString();
    }

    /** The first step from index on that is possible with this many balls in the robot (a corrected number can fill it early). */
    static int nextPossible(List<Step> steps, int index, int held) {
        while (index < steps.size()) {
            Step step = steps.get(index);
            if (step.isOut ? held > 0 : held + step.front + step.back <= CAPACITY) {
                break;
            }
            index++;
        }
        return index;
    }

    static int groupStart(List<Step> steps, int index) {
        while (index > 0 && steps.get(index - 1).group == steps.get(index).group) {
            index--;
        }
        return index;
    }

    static int nextGroup(List<Step> steps, int index) {
        int group = steps.get(index).group;
        while (index < steps.size() && steps.get(index).group == group) {
            index++;
        }
        return index;
    }

    @Override
    protected void initializeRobot() {
        super.initializeRobot();
        intake = new Intake(opModeUtilities);
        stopper = new Stopper(opModeUtilities);
        // Open first, or the close is never sent: a stopper left closed by the last OpMode is off but still reads as closed.
        stopper.open();
        stopper.close();
        logFile = new KFileWriter("BeamSysId", opModeUtilities);
        BallCountConfig.LOG_BEAMS = true;
        startBallCount(intake, stopper, 0);
        log("event=config names=" + Arrays.toString(BallCountConfig.DEVICE_NAMES) + " blockedIsLow=" + BallCountConfig.BLOCKED_IS_LOW
                + " readPeriodMs=" + BallCountConfig.READ_PERIOD_MS + " available=" + ballCountAction.isAvailable()
                + String.format(Locale.US, " mergeInFront=%.1f mergeInBack=%.1f mergeOut=%.1f oneBallMs=%.0f parkedOuterMs=%.0f parkedInnerMs=%.0f",
                BallCountConfig.BLOCK_MERGE_IN_FRONT_MS, BallCountConfig.BLOCK_MERGE_IN_BACK_MS, BallCountConfig.BLOCK_MERGE_OUT_MS,
                BallCountConfig.BLOCK_ONE_BALL_MS, BallCountConfig.PARKED_OUTER_MS, BallCountConfig.PARKED_INNER_MS));
    }

    @Override
    public void runOpMode() {
        initializeRobot();
        try {
            while (opModeInInit()) {
                telemetry.addLine("BeamSysId: have 4 balls ready, robot EMPTY, then press START");
                telemetry.addLine(ballCountAction.getTelemetryLine());
                telemetry.update();
            }
            if (!ballCountAction.isAvailable()) {
                while (opModeIsActive()) {
                    telemetry.addLine(ballCountAction.getTelemetryLine()); // says which sensor is missing
                    telemetry.update();
                }
                return;
            }
            loadSampler = new IntakeLoadSampler(ballCountAction.getReader().getBlockCounter());
            intake.lower();
            setLastStopperAction(new CloseStopperAction(stopper));
            startStep(0);
            lastLoopMs = nowMs();
            while (opModeIsActive()) {
                opModeUtilities.clearBulkCache();
                SharedData.refreshVoltage(hardwareMap); // at most twice a second
                updateActions();
                runIntake();
                handleButtons();
                show();
            }
        } finally {
            intake.stop();
            BallCountConfig.LOG_BEAMS = false;
            cleanupRobot(); // stops the reading thread
            logResult();
            logFile.close();
        }
    }

    /** Only while a button is held. Every step can be reversed (a jam), but only trials with balls going in can run inward. */
    private void runIntake() {
        double nowMs = nowMs();
        boolean isOutStep = isClearing || !isFinished() && steps.get(index).isOut;
        boolean isReverse = kGamePad1.isRightBumperPressed();
        boolean isInward = kGamePad1.isRightTriggerPressed() && !isReverse && !isOutStep;
        intake.run(isReverse ? -1 : isInward ? IntakeConfig.intakePower : 0);
        intake.update();
        if (loadSampler.sample(intake, true, nowMs)) {
            log(loadSampler.toLogLine(intake) + " real=" + held);
        }
        boolean isEnoughNow = isReverse && isOutStep ? ranMs >= REVERSE_RUN_MS
                : isInward && loadSampler.isSteady(ENOUGH_HOLD_MS, ENOUGH_AFTER_BALL_MS, nowMs);
        if (isEnoughNow && !isEnough) {
            isEnough = true;
            gamepad1.rumble(300);
        }
        if (isReverse || isInward) {
            ranMs += nowMs - lastLoopMs;
            lastMoveMs = nowMs;
            isReversed |= isReverse && !isOutStep;
        }
        lastLoopMs = nowMs;
    }

    private void handleButtons() {
        // Read them all every loop, or an old press shows up later.
        boolean isBinding = kGamePad1.isStartButtonPressed(); // start + A / B picks the gamepad
        boolean a = kGamePad1.isButtonAFirstPressed() && !isBinding;
        boolean b = kGamePad1.isButtonBFirstPressed() && !isBinding;
        boolean x = kGamePad1.isButtonXFirstPressed();
        boolean y = kGamePad1.isButtonYFirstPressed();
        boolean up = kGamePad1.isDpadUpFirstPressed();
        boolean down = kGamePad1.isDpadDownFirstPressed();
        boolean right = kGamePad1.isDpadRightFirstPressed();
        if (isMoving()) {
            return; // also keeps the slow fit away from running motors
        }
        if (isFinished()) {
            if (y && result != null) {
                try {
                    result.apply();
                    isApplied = true;
                    log("event=apply");
                } catch (RuntimeException e) {
                    onFitError(e);
                }
            }
            if (a || y) {
                zeroCounts();
            }
        } else if (right) {
            log("event=finish step=" + index);
            startStep(steps.size());
        } else if (x) {
            log("event=skip step=" + index);
            lastStepText = "SKIPPED that group";
            isClearing |= held > 0 || ranMs > 0;
            startStep(nextGroup(steps, index));
        } else if (isClearing) {
            if (a) {
                held = 0;
                isClearing = false;
                lastStepText = "Robot emptied";
                startStep(index);
            }
        } else if (b) {
            logTrial(false);
            lastStepText = "NOT SAVED, starting this group again";
            isClearing = true;
            startStep(groupStart(steps, index));
        } else if (a && canAccept()) {
            accept();
        } else if ((up || down) && canCorrect()) {
            real = Math.max(0, Math.min(CAPACITY - held, real + (up ? 1 : -1)));
        }
    }

    private boolean canAccept() {
        return !isReversed && ranMs > 0 && ranMs >= (index == 0 ? EMPTY_RUN_MS : steps.get(index).isOut ? REVERSE_RUN_MS : 0);
    }

    private boolean canCorrect() {
        Step step = steps.get(index);
        return !isClearing && (step.front > 0) != (step.back > 0);
    }

    private void accept() {
        logTrial(true);
        Step step = steps.get(index);
        List<String> recorded;
        synchronized (lock) {
            recorded = lines;
            lines = new ArrayList<>();
        }
        telemetry.addLine("Working, wait...");
        telemetry.update();
        try {
            List<BeamSysId.Event> events = new ArrayList<>();
            for (String line : recorded) {
                BeamSysId.Event event = BeamSysId.Event.parse(line);
                if (event != null) {
                    events.add(event);
                }
            }
            trials.add(step.isOut ? BeamSysId.Trial.out(held, events) : BeamSysId.Trial.in(frontIn(step), backIn(step), events));
            double startMs = nowMs();
            result = BeamSysId.fit(trials);
            fitError = null;
            log(String.format(Locale.US, "event=fit trials=%d ms=%.0f", trials.size(), nowMs() - startMs));
        } catch (RuntimeException e) {
            onFitError(e);
        }
        int added = frontIn(step) + backIn(step);
        lastStepText = "SAVED: " + (step.isOut ? "removed " + balls(held) : "added " + balls(added));
        held = step.isOut ? 0 : held + added;
        int counted = getCount();
        if (index == 0) {
            log("event=calibrateEmpty done=" + loadSampler.calibrateEmpty());
        } else { // the empty run is too easy for the score
            counterSteps++;
            counterRight += counted == held ? 1 : 0;
        }
        log("event=count real=" + held + " counted=" + counted + " step=" + index + String.format(Locale.US, " sure=%.2f enough=%b readMs=%.1f worstMs=%.0f failed=%d",
                ballCountAction.getReader().getBlockCounter().getConfidence(), isEnough, ballCountAction.getReader().getReadPeriodMs(),
                ballCountAction.getReader().getWorstReadPeriodMs(), ballCountAction.getReader().getFailedReads()));
        lastStepText += counted == held ? ", counter RIGHT" : ", counter WRONG: said " + counted + ", really " + held;
        startStep(index + 1);
    }

    private void onFitError(RuntimeException e) {
        fitError = e.toString();
        KLog.e("BeamSysId", "event=fitError", e);
        log("event=fitError " + fitError);
    }

    /** real only differs from the step for one-side trials. */
    private int frontIn(Step step) {
        return step.back > 0 ? step.front : real;
    }

    private int backIn(Step step) {
        return step.front > 0 ? step.back : step.back > 0 ? real : 0;
    }

    /** Goes to this step, or the next one that is possible, and starts a new recording. */
    private void startStep(int newIndex) {
        index = isClearing ? newIndex : nextPossible(steps, newIndex, held);
        ranMs = 0;
        isEnough = false;
        isReversed = false;
        if (held == 0 && !isClearing) {
            ballCountAction.getReader().getBlockCounter().setCount(0);
        }
        if (isFinished()) {
            isClearing = false;
            zeroCounts();
        } else {
            real = Math.max(steps.get(index).front, steps.get(index).back);
        }
        synchronized (lock) {
            lines = new ArrayList<>();
        }
        ballCountAction.getReader().setRawLineListener(this::onRawLine); // again: it then logs the current state first
    }

    private boolean isFinished() {
        return index >= steps.size();
    }

    private boolean isMoving() {
        return nowMs() - lastMoveMs < SETTLE_MS;
    }

    private static boolean isAnyBeamBlocked() {
        BeamBreakData data = SharedData.getBeamBreakData();
        for (int i = 0; i < BallCountConfig.DEVICE_NAMES.length; i++) {
            if (data.isBlocked(i)) {
                return true;
            }
        }
        return false;
    }

    private int getCount() {
        return ballCountAction.getReader().getBlockCounter().getCount();
    }

    private void zeroCounts() {
        BeamBreakBlockCounter counter = ballCountAction.getReader().getBlockCounter();
        frontZero = counter.getFrontTotal();
        backZero = counter.getBackTotal();
        counter.setCount(0);
    }

    /** On the reading thread. */
    private void onRawLine(String line) {
        synchronized (lock) {
            lines.add(line);
            logFile.writeLine(line);
        }
    }

    private void log(String line) {
        KLog.d(BeamBreakPairReader.RAW_TAG, line);
        synchronized (lock) {
            logFile.writeLine(line);
        }
    }

    private void logTrial(boolean isAccepted) {
        Step step = steps.get(index);
        log(String.format(Locale.US, "event=trial kind=%s front=%d back=%d out=%d accepted=%d step=%d", step.isOut ? "out" : "in",
                step.isOut ? 0 : frontIn(step), step.isOut ? 0 : backIn(step), step.isOut ? held : 0, isAccepted ? 1 : 0, index));
    }

    private void logResult() {
        if (result == null) {
            return;
        }
        log("event=result counter " + counterRight + "/" + counterSteps + "  fit " + scoreText());
        try {
            for (String line : result.toConfigLines()) {
                log("event=result " + line);
            }
        } catch (RuntimeException e) {
            onFitError(e);
        }
        for (String warning : result.warnings) {
            log("event=warning " + warning);
        }
    }

    private String scoreText() {
        return String.format(Locale.US, "FRONT %d/%d  BACK %d/%d  OUT %d/%d", result.front.right, result.front.trials,
                result.back.right, result.back.trials, result.outRight, result.outTrials);
    }

    private void show() {
        if (isFinished()) {
            showResult();
        } else {
            showStep();
        }
        if (fitError != null) {
            telemetry.addLine("! FIT FAILED: " + fitError);
        }
        telemetry.addLine(ballCountAction.getTelemetryLine());
        telemetry.update();
    }

    private void showStep() {
        Step step = steps.get(index);
        telemetry.addLine(progressText(index, steps.size()));
        if (!lastStepText.isEmpty()) {
            telemetry.addLine("Last: " + lastStepText);
        }
        telemetry.addLine();
        if (loadSampler.isStalled()) {
            telemetry.addLine("!!! MOTOR STALLED: LET GO OF RT !!!");
        }
        if (isClearing) {
            telemetry.addLine("NOW: REMOVE all balls: hold RB (not recorded)");
            telemetry.addLine("Then press A when it is empty. Next: " + stepText(step, 0));
        } else {
            telemetry.addLine("NOW: " + stepText(step, held));
            if (isMoving()) {
                telemetry.addLine(isEnough ? ">>> GOT IT, LET GO <<<" : "KEEP HOLDING...");
            } else if (isReversed) {
                telemetry.addLine("You reversed, so the number is unknown: press B");
            } else if (canAccept()) {
                telemetry.addLine(step.isOut ? "Is it EMPTY, all " + balls(held) + " removed? A = yes, B = no"
                        : "Added " + balls(frontIn(step) + backIn(step)) + "? A = yes, B = it went wrong");
            } else if (ranMs > 0) {
                telemetry.addLine(step.isOut ? "Hold RB longer (2 seconds)" : "Hold RT longer");
            } else if (held == 0 && isAnyBeamBlocked()) {
                telemetry.addLine("! A BEAM IS BLOCKED, the robot should be EMPTY: take that ball out first");
            }
        }
        telemetry.addLine();
        telemetry.addData("In the robot before this step", isClearing ? "?" : balls(held));
        if (canCorrect()) {
            telemetry.addData("Added in this step (dpad up/down to fix)", real);
        }
        telemetry.addData("Counter says now", "%d  (%.0f%% sure)", getCount(), 100 * ballCountAction.getReader().getBlockCounter().getConfidence());
        telemetry.addData("Counter right", "%d of %d", counterRight, counterSteps);
        if (result != null) {
            telemetry.addData("Beam fit", scoreText());
            if (!result.warnings.isEmpty()) {
                telemetry.addLine("! " + result.warnings.get(0));
            }
        }
        telemetry.addLine();
        telemetry.addLine("HOLD RT in | HOLD RB out | let go = stop");
        telemetry.addLine("X skip this group | dpad right finish now");
    }

    private void showResult() {
        if (result == null) {
            telemetry.addLine("NO RESULT: no trial was accepted");
        } else {
            telemetry.addLine(isApplied ? "NOW: check the counts below, then copy these lines into BallCountConfig"
                    : "NOW: press Y to use this result until the app restarts");
            telemetry.addData("COUNTER right (beams + motor speed)", "%d of %d", counterRight, counterSteps);
            telemetry.addData("FRONT", "%d/%d right, honest score %d", result.front.right, result.front.trials, result.front.rightLeftOut);
            telemetry.addData("BACK", "%d/%d right, honest score %d", result.back.right, result.back.trials, result.back.rightLeftOut);
            telemetry.addData("OUT", "%d/%d right", result.outRight, result.outTrials);
            try {
                for (String line : result.toConfigLines()) {
                    telemetry.addLine(line);
                }
            } catch (RuntimeException e) {
                fitError = e.toString();
            }
            for (String warning : result.warnings.subList(0, Math.min(WARNINGS_SHOWN, result.warnings.size()))) {
                telemetry.addLine("! " + warning);
            }
        }
        BeamBreakBlockCounter counter = ballCountAction.getReader().getBlockCounter();
        telemetry.addLine();
        telemetry.addLine(isApplied ? "--- LIVE, NEW settings ---" : "--- LIVE, OLD settings ---");
        telemetry.addData("FRONT in", counter.getFrontTotal() - frontZero);
        telemetry.addData("BACK in", counter.getBackTotal() - backZero);
        telemetry.addData("In the robot", counter.getCount());
        telemetry.addLine("HOLD RT in | HOLD RB out | A = zero (robot empty)");
    }

    private static double nowMs() {
        return System.nanoTime() / 1e6;
    }
}
