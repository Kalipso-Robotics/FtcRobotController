package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.stopper.CloseStopperAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BeamBreakConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakBlockCounter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakPairReader;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeLoadSampler;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

/**
 * Hold RT: both intakes run and stop by themselves at 4 balls, by BeamBreakBlockCounter (the counter BeamSysId tunes).
 * Start with the robot EMPTY. RB = reverse, A = the robot is empty, count from 0. Does not drive or shoot.
 * Everything is in RobotLogs/BeamBreakIntakingTest_*.csv.
 */
@TeleOp(name = "BeamBreakIntakingTest", group = "Test")
public class BeamBreakIntakingTest extends KOpMode {
    private KFileWriter logFile;
    private Intake intake;
    private Stopper stopper;

    @Override
    protected void initializeRobot() {
        super.initializeRobot();
        intake = new Intake(opModeUtilities);
        stopper = new Stopper(opModeUtilities);
        // Open first, or the close is never sent: a stopper left closed by the last OpMode is off but still reads as closed.
        stopper.open();
        stopper.close();
        logFile = new KFileWriter("BeamBreakIntakingTest", opModeUtilities);
        BallCountConfig.LOG_BEAMS = true;
        startBallCount(intake, stopper, 0);
    }

    @Override
    public void runOpMode() {
        initializeRobot();
        try {
            while (opModeInInit()) {
                telemetry.addLine("Robot EMPTY, then press START");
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
            runTest();
        } finally {
            intake.stop();
            BallCountConfig.LOG_BEAMS = false;
            cleanupRobot(); // stops the reading thread, so nothing writes to the file after this
            logFile.close();
        }
    }

    private void runTest() {
        BeamBreakPairReader reader = ballCountAction.getReader();
        BeamBreakBlockCounter counter = reader.getBlockCounter();
        IntakeLoadSampler loadSampler = new IntakeLoadSampler(counter);
        reader.setRawLineListener(this::writeLine);
        intake.lower();
        setLastStopperAction(new CloseStopperAction(stopper));

        double fullSinceMs = Double.NaN; // stays set until RB or A, so the intakes don't restart if the count flickers
        boolean isStopped = false;
        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            SharedData.refreshVoltage(hardwareMap); // at most twice a second
            updateActions();
            double nowMs = System.nanoTime() / 1e6;

            boolean isReverse = kGamePad1.isRightBumperPressed();
            boolean isEmptied = kGamePad1.isButtonAFirstPressed() && !kGamePad1.isStartButtonPressed();
            if (isEmptied) {
                ballCountAction.setCount(0);
                counter.setCount(0);
                log("event=setCount count=0");
            }
            int count = counter.getCount();
            if (isReverse || isEmptied) {
                fullSinceMs = Double.NaN;
                isStopped = false;
            } else if (Double.isNaN(fullSinceMs) && count >= BeamBreakConfig.CAPACITY) {
                fullSinceMs = nowMs;
            }
            // Run on a little, so the 4th ball gets past the beams.
            if (!isStopped && nowMs - fullSinceMs >= BallCountConfig.INTAKE_RUN_ON_MS) {
                isStopped = true;
                log("event=fullStop t=" + nowMs + " count=" + count + " old=" + ballCountAction.getCount());
                gamepad1.rumble(300);
            }

            intake.run(isReverse ? -1 : kGamePad1.isRightTriggerPressed() && !isStopped ? IntakeConfig.intakePower : 0);
            intake.update();
            if (loadSampler.sample(intake, true, nowMs)) {
                log(loadSampler.toLogLine(intake) + " count=" + count);
            }

            if (loadSampler.isStalled()) {
                telemetry.addLine("!!! MOTOR STALLED: LET GO !!!");
            }
            telemetry.addLine(isStopped ? ">>> FULL: STOPPED <<<" : "Hold RT to intake");
            telemetry.addData("Balls", "%d of %d (%.0f%% sure)", count, BeamBreakConfig.CAPACITY, 100 * counter.getConfidence());
            telemetry.addData("Old counter", ballCountAction.getTelemetryLine());
            telemetry.addLine("RT intake | RB reverse | A robot is empty, count from 0");
            telemetry.update();
        }
    }

    private void log(String line) {
        KLog.d(BeamBreakPairReader.RAW_TAG, line);
        writeLine(line);
    }

    /** The beam reading thread writes here too. */
    private synchronized void writeLine(String line) {
        logFile.writeLine(line);
    }
}
