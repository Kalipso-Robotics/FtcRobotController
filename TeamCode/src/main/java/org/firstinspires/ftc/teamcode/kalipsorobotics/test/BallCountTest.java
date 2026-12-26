package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BeamBreakConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeLoadSampler;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.beambreak.WaitForBallCountAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.stopper.CloseStopperAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.stopper.OpenStopperAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakPairReader;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.Arrays;
import java.util.Locale;

/**
 * Bring-up and tuning for the ball counter. Does not drive and does not spin the shooter.
 * First roll one ball by hand in through each intake. That side's beams must go: outer BLOCKED, both BLOCKED, only inner
 * BLOCKED, both clear. Wrong side or order: fix DEVICE_NAMES. BLOCKED with nothing there: flip BLOCKED_IS_LOW.
 *
 * GP1: RT intake (stops by itself when the count reaches 4; press again to run it anyway), RB reverse, Y hold = stopper open and feed, dpad up / down = how many balls are REALLY in the robot
 * (saved in the log at once), A = robot is empty, start over from 0.
 *
 * One log is enough: move a ball, let it settle, set the real number, repeat. Every beam change is logged with its raw pin
 * levels (see BeamBreakPairReader.logBeams), in logcat as KLog_BeamBreak_Raw and in a new RobotLogs/BallCountTest_*.csv.
 * While an intake runs, event=motor lines in between give each side's RPS on the same clock, and mA with BallCountConfig.LOG_CURRENT.
 * The stopper is closed except while Y is held.
 *
 * The screen walks through SETS: dpad right = next set, dpad left = back. Then pull the file and run
 * pythonScripts/score_ball_count.py on it: it compares every method with the real number and refits the current formulas.
 */
@TeleOp(name = "BallCountTest", group = "Test")
public class BallCountTest extends KOpMode {
    private static final String[] SETS = {
            "4 in the FRONT, one at a time",
            "4 in the BACK, one at a time",
            "4 in the FRONT again",
            "4 in the BACK again",
            "front, back, front, back",
            "2 in the FRONT, then 2 in the BACK",
            "4 TOUCHING in the FRONT, one RT hold, then dpad up x4",
            "4 TOUCHING in the BACK, one RT hold, then dpad up x4",
            "4 in the FRONT, then RB out one at a time, dpad down each",
    };

    private Intake intake;
    private Stopper stopper;
    private boolean wasFeeding = false;
    private int countAtPress = 0; // when RT went down
    private boolean isFullStop = false;
    private int setIndex = 0;
    private IntakeLoadSampler loadSampler; // null when a sensor is missing
    private KFileWriter logFile;
    private int realCount = 0;
    // The last beam states of each side, oldest first, [outer inner]: a passing ball is too quick to see live. Written by the reading thread.
    private volatile String frontPattern = "";
    private volatile String backPattern = "";

    @Override
    protected void initializeRobot() {
        super.initializeRobot();
        intake = new Intake(opModeUtilities);
        stopper = new Stopper(opModeUtilities);
        // Open first, or the close is never sent: a stopper left closed by the last OpMode is off but still reads as closed.
        stopper.open();
        stopper.close();
        logFile = new KFileWriter("BallCountTest", opModeUtilities);
        BallCountConfig.LOG_BEAMS = true;
        startBallCount(intake, stopper, 0);
        log(String.format(Locale.US, "event=config names=%s controlHub=%b blockedIsLow=%b readPeriodMs=%d clearFlickerMs=%.1f fullShotMs=%.0f"
                        + " msPerBallShot=%.0f justEnteredMs=%.0f available=%b",
                Arrays.toString(BallCountConfig.DEVICE_NAMES), BallCountConfig.ON_CONTROL_HUB, BallCountConfig.BLOCKED_IS_LOW,
                BallCountConfig.READ_PERIOD_MS, BallCountConfig.CLEAR_FLICKER_MS, BallCountConfig.FULL_SHOT_MS,
                BallCountConfig.MS_PER_BALL_SHOT, BallCountConfig.JUST_ENTERED_MS, ballCountAction.isAvailable()));
        if (ballCountAction.isAvailable()) {
            ballCountAction.getReader().setRawLineListener(this::onRawLine);
            loadSampler = new IntakeLoadSampler(ballCountAction.getReader().getBlockCounter());
        }
    }

    @Override
    public void runOpMode() {
        initializeRobot();
        while (opModeInInit()) {
            showCount();
        }
        intake.lower();
        logSet();
        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            SharedData.refreshVoltage(hardwareMap); // at most twice a second
            boolean feeding = kGamePad1.isYPressed();
            if (lastStopperAction == null || feeding != wasFeeding) {
                setLastStopperAction(feeding ? new OpenStopperAction(stopper) : new CloseStopperAction(stopper));
                wasFeeding = feeding;
            }
            updateActions();
            if (feeding) {
                intake.run(IntakeConfig.SHOT_FEED_POWER); // the same feed a shot uses
            } else if (kGamePad1.isRightBumperPressed()) {
                intake.run(-1);
            } else {
                boolean isIn = kGamePad1.isRightTriggerPressed();
                if (!isIn) {
                    countAtPress = getCombinedCount();
                    isFullStop = false;
                } else if (!isFullStop && getCombinedCount() == BeamBreakConfig.CAPACITY && countAtPress < BeamBreakConfig.CAPACITY) {
                    isFullStop = true;
                    log("event=fullStop t=" + System.nanoTime() / 1e6);
                }
                intake.run(isIn && !isFullStop ? IntakeConfig.intakePower : 0);
            }
            intake.update();
            if (loadSampler != null && loadSampler.sample(intake, !feeding, System.nanoTime() / 1e6)) {
                log(loadSampler.toLogLine(intake) + " real=" + realCount + " count=" + ballCountAction.getCount());
            }

            if (kGamePad1.isDpadUpFirstPressed()) {
                setRealCount(realCount + 1);
            }
            if (kGamePad1.isDpadDownFirstPressed()) {
                setRealCount(Math.max(0, realCount - 1));
            }
            if (kGamePad1.isButtonAFirstPressed() && !kGamePad1.isStartButtonPressed()) {
                ballCountAction.setCount(0);
                if (ballCountAction.isAvailable()) {
                    ballCountAction.getReader().getBlockCounter().setCount(0);
                }
                log("event=setCount count=" + ballCountAction.getCount());
                setRealCount(0);
            }
            if (kGamePad1.isDpadRightFirstPressed()) {
                setIndex = Math.min(SETS.length - 1, setIndex + 1);
                logSet();
            }
            if (kGamePad1.isDpadLeftFirstPressed()) {
                setIndex = Math.max(0, setIndex - 1);
                logSet();
            }
            showCount();
        }
        BallCountConfig.LOG_BEAMS = false;
        cleanupRobot(); // stops the reading thread, so nothing writes to the file after this
        logFile.close();
    }

    private int getCombinedCount() {
        return ballCountAction.isAvailable() ? ballCountAction.getReader().getBlockCounter().getCount() : 0;
    }

    private String sureText() {
        return String.format(Locale.US, "  (%.0f%% sure)", 100 * ballCountAction.getReader().getBlockCounter().getConfidence());
    }

    private void logSet() {
        log("event=set set=" + (setIndex + 1) + " " + SETS[setIndex]);
    }

    private void setRealCount(int count) {
        realCount = count;
        log(String.format(Locale.US, "event=real real=%d count=%d combined=%d t=%.1f",
                realCount, ballCountAction.getCount(), getCombinedCount(), System.nanoTime() / 1e6));
    }

    private void onRawLine(String line) {
        logFile.writeLine(line);
        frontPattern = addState(frontPattern, line, "front=[");
        backPattern = addState(backPattern, line, "back=[");
    }

    /** Adds this line's [outer inner] state to the pattern if it is a new one, keeping the last 8. */
    static String addState(String pattern, String line, String key) {
        int start = line.indexOf(key) + key.length();
        String state = line.substring(start, start + 2);
        if (pattern.endsWith(state)) {
            return pattern;
        }
        String longer = pattern.isEmpty() ? state : pattern + "  " + state;
        return longer.length() > 8 * 4 - 2 ? longer.substring(4) : longer;
    }

    /** To logcat and the file, between the raw beam lines. */
    private void log(String line) {
        KLog.d(BeamBreakPairReader.RAW_TAG, line);
        logFile.writeLine(line);
    }

    private void showCount() {
        BeamBreakData data = SharedData.getBeamBreakData();
        if (loadSampler != null && loadSampler.isStalled()) {
            telemetry.addLine("!!! MOTOR STALLED: LET GO OF RT !!!");
        }
        if (isFullStop) {
            telemetry.addLine(">>> FULL: intake stopped. Let go of RT, press again to run it anyway <<<");
        }
        telemetry.addData("Set " + (setIndex + 1) + " of " + SETS.length, SETS[setIndex]);
        telemetry.addLine();
        telemetry.addLine("--- BALLS ---");
        telemetry.addData("Really in (you)", realCount);
        telemetry.addData("COUNTER (beams + motor speed)", ballCountAction.isAvailable() ? getCombinedCount() + sureText() : "--");
        telemetry.addData("Old counter", data.hasData() ? ballCountAction.getCount() + (ballCountAction.isEstimated() ? " (guess)" : "") : "--");
        telemetry.addLine();
        telemetry.addData("Status", statusText(data));
        if (data.hasData()) {
            String levels = ballCountAction.getReader().getRawLevels();
            telemetry.addLine("--- RAW BEAMS ---");
            telemetry.addData("Front outer", beamText(data, levels, 0));
            telemetry.addData("Front inner", beamText(data, levels, 1));
            telemetry.addData("Back outer", beamText(data, levels, 3));
            telemetry.addData("Back inner", beamText(data, levels, 2));
            telemetry.addLine("--- LAST STATES (outer inner, X = blocked) ---");
            telemetry.addData("Front", frontPattern);
            telemetry.addData("Back", backPattern);
        }
        telemetry.addData("Stopper", stopper.getStopper().getTargetPosition() == ModuleConfig.STOPPER_SERVO_OPEN_POS ? "OPEN" : "closed");
        if (ballCountAction.isAvailable()) {
            BeamBreakPairReader reader = ballCountAction.getReader();
            telemetry.addData("Reads", "every %.1f ms, worst %.0f, failed %d", reader.getReadPeriodMs(), reader.getWorstReadPeriodMs(), reader.getFailedReads());
        }
        telemetry.addLine();
        telemetry.addLine("RT intake | RB reverse | hold Y shoot feed");
        telemetry.addLine("Dpad up/down balls really in | A empty, start over");
        telemetry.addLine("Dpad right/left next/previous set");
        telemetry.update();
    }

    private String statusText(BeamBreakData data) {
        if (!ballCountAction.isAvailable()) {
            return ballCountAction.getTelemetryLine(); // says which sensor is missing
        }
        if (!data.isFresh(WaitForBallCountAction.MAX_DATA_AGE_MS)) {
            return "NOT READING";
        }
        return ballCountAction.isCountReliable() ? "OK" : "BEAM STUCK";
    }

    /** Pin level, then what it means. Order: front outer, front inner, back inner, back outer (DEVICE_NAMES). */
    private static String beamText(BeamBreakData data, String levels, int index) {
        return (levels.charAt(index) == 'H' ? "HIGH" : "LOW") + "   " + (data.isBlocked(index) ? "BLOCKED" : "clear");
    }
}
