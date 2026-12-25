package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.stopper.CloseStopperAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakBlockCounter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakPairReader;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamSysId;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;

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
 * Everything is also in RobotLogs/BeamSysId_*.csv.
 */
@TeleOp(name = "BeamSysId", group = "Test")
public class BeamSysIdOpMode extends KOpMode {
    static final int CAPACITY = 4;
    private static final int ROUNDS = 2;
    private static final double EMPTY_RUN_MS = 2000;
    /** No answers this soon after the intake stops: balls are still rolling. */
    private static final double SETTLE_MS = 300;
    private static final int WARNINGS_SHOWN = 3;

    /** One recorded trial. A group is redone from its first step after a mistake. */
    static final class Step {
        final int group;
        final int front;
        final int back;
        final boolean isOut;
        final String text;

        Step(int group, int front, int back, boolean isOut, String text) {
            this.group = group;
            this.front = front;
            this.back = back;
            this.isOut = isOut;
            this.text = text;
        }
    }

    private final List<Step> steps = buildSteps();
    private int index = 0; // steps.size() = result page
    private boolean isClearing = false; // empty the robot first, not recorded, then do steps[index]
    private int held = 0; // balls in the robot by the accepted trials
    private int real = 0; // balls that really went in this trial (dpad)
    private double ranMs = 0; // intake time in this trial
    private boolean isReversed = false; // RB in a trial with balls going in: the number is no longer known
    private double lastLoopMs = 0;
    private double lastMoveMs = 0;

    private final List<BeamSysId.Trial> trials = new ArrayList<>();
    private BeamSysId.Result result = null;
    private String fitError = null;
    private boolean isApplied = false;
    private int frontZero = 0;
    private int backZero = 0;

    private final Object lock = new Object(); // for lines and logFile: the reading thread writes both too
    private List<String> lines = new ArrayList<>();
    private KFileWriter logFile;
    private Intake intake;
    private Stopper stopper;

    static List<Step> buildSteps() {
        List<Step> steps = new ArrayList<>();
        steps.add(new Step(0, 0, 0, false, "robot EMPTY, touch nothing, hold RT 2 seconds"));
        for (int round = 0; round < ROUNDS; round++) {
            addGroup(steps, CAPACITY, 1, 0, "put 1 ball in the FRONT, hold RT");
            addGroup(steps, CAPACITY, 0, 1, "put 1 ball in the BACK, hold RT");
            addGroup(steps, 1, 4, 0, "4 balls TOUCHING in the FRONT, one RT hold");
            addGroup(steps, 1, 0, 4, "4 balls TOUCHING in the BACK, one RT hold");
            addGroup(steps, 1, 2, 2, "2 balls in the FRONT, then 2 in the BACK, one RT hold");
        }
        return steps;
    }

    private static void addGroup(List<Step> steps, int times, int front, int back, String text) {
        int group = steps.get(steps.size() - 1).group + 1;
        for (int i = 0; i < times; i++) {
            steps.add(new Step(group, front, back, false, text));
        }
        steps.add(new Step(group, 0, 0, true, "all balls OUT, hold RB until the robot is empty"));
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
                + " readPeriodMs=" + BallCountConfig.READ_PERIOD_MS + " available=" + ballCountAction.isAvailable());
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
            intake.lower();
            setLastStopperAction(new CloseStopperAction(stopper));
            startStep(0);
            lastLoopMs = nowMs();
            while (opModeIsActive()) {
                opModeUtilities.clearBulkCache();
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
            isClearing |= held > 0 || ranMs > 0;
            startStep(nextGroup(steps, index));
        } else if (isClearing) {
            if (a) {
                held = 0;
                isClearing = false;
                startStep(index);
            }
        } else if (b) {
            logTrial(false);
            isClearing = true;
            startStep(groupStart(steps, index));
        } else if (a && canAccept()) {
            accept();
        } else if ((up || down) && canCorrect()) {
            real = Math.max(0, Math.min(CAPACITY - held, real + (up ? 1 : -1)));
        }
    }

    private boolean canAccept() {
        return !isReversed && ranMs > 0 && (index > 0 || ranMs >= EMPTY_RUN_MS);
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
        held = step.isOut ? 0 : held + frontIn(step) + backIn(step);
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
        isReversed = false;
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
        log("event=result " + scoreText());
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
        if (isClearing) {
            telemetry.addLine("NOW: EMPTY the robot, hold RB (not recorded)");
            telemetry.addLine("Then A when it is empty. After that: " + step.text);
        } else {
            telemetry.addLine("NOW: " + step.text);
            if (isMoving()) {
                telemetry.addLine("Let go when done, then answer");
            } else if (isReversed) {
                telemetry.addLine("You reversed, so the number is unknown: press B");
            } else if (canAccept()) {
                telemetry.addLine(step.isOut ? "Is it EMPTY, did " + held + " come out? A = yes, B = no"
                        : "Did " + (frontIn(step) + backIn(step)) + " go in? A = yes, B = it went wrong");
            } else if (index == 0 && ranMs > 0) {
                telemetry.addLine("Hold RT longer");
            }
        }
        telemetry.addLine();
        telemetry.addData("Step", "%d of %d", index + 1, steps.size());
        telemetry.addData("In the robot before this step", isClearing ? "?" : held);
        if (canCorrect()) {
            telemetry.addData("Really went in (dpad up/down)", real);
        }
        if (result != null) {
            telemetry.addData("Score", scoreText());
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
