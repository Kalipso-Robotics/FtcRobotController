package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.beambreak.WaitForBallCountAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakPairReader;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

/**
 * Bring-up and tuning for the ball counter. Does not drive and does not spin the shooter.
 * First roll one ball by hand in through each intake. That side's beams must go: outer BLOCKED, both BLOCKED, only inner
 * BLOCKED, both clear. Wrong side or order: fix DEVICE_NAMES. BLOCKED with nothing there: flip BLOCKED_IS_LOW.
 *
 * GP1: RT intake, RB reverse, Y hold = stopper open and feed, dpad up / down = correct the count, A = count 0,
 * X = log beams on / off (for pythonScripts/tune_ball_count.py).
 */
@TeleOp(name = "BallCountTest", group = "Test")
public class BallCountTest extends KOpMode {
    private Intake intake;
    private Stopper stopper;

    @Override
    protected void initializeRobot() {
        super.initializeRobot();
        intake = new Intake(opModeUtilities);
        stopper = new Stopper(opModeUtilities);
        startBallCount(intake, stopper, 0);
    }

    @Override
    public void runOpMode() {
        initializeRobot();
        while (opModeInInit()) {
            showCount();
        }
        intake.lower();
        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            boolean feeding = kGamePad1.isYPressed();
            stopper.getStopper().setTargetPosition(feeding ? ModuleConfig.STOPPER_SERVO_OPEN_POS : ModuleConfig.STOPPER_SERVO_CLOSED_POS);
            if (feeding) {
                intake.runRPS(IntakeConfig.FEED_RPS); // the same feed a shot uses
            } else if (kGamePad1.isRightBumperPressed()) {
                intake.run(-1);
            } else {
                intake.run(kGamePad1.isRightTriggerPressed() ? IntakeConfig.intakePower : 0);
            }
            intake.update();

            if (kGamePad1.isDpadUpFirstPressed()) {
                ballCountAction.setCount(ballCountAction.getCount() + 1);
            }
            if (kGamePad1.isDpadDownFirstPressed()) {
                ballCountAction.setCount(ballCountAction.getCount() - 1);
            }
            if (kGamePad1.isButtonAFirstPressed() && !kGamePad1.isStartButtonPressed()) {
                ballCountAction.setCount(0);
            }
            if (kGamePad1.isButtonXFirstPressed()) {
                BallCountConfig.LOG_BEAMS = !BallCountConfig.LOG_BEAMS;
            }
            showCount();
        }
        BallCountConfig.LOG_BEAMS = false;
        cleanupRobot();
    }

    private void showCount() {
        BeamBreakData data = SharedData.getBeamBreakData();
        telemetry.addData("BALLS", !data.hasData() ? "--" : ballCountAction.getCount() + " / " + data.getCapacity()
                + (ballCountAction.isEstimated() ? "  (guess after a partial shot)" : ""));
        telemetry.addData("Status", statusText(data));
        if (data.hasData()) {
            telemetry.addData("Front beams", "outer %s   inner %s", beamText(data, 0), beamText(data, 1));
            telemetry.addData("Back beams", "outer %s   inner %s", beamText(data, 3), beamText(data, 2));
        }
        if (ballCountAction.isAvailable()) {
            BeamBreakPairReader reader = ballCountAction.getReader();
            telemetry.addData("Read time", "%.1f ms (want under 5), worst %.0f ms", reader.getReadPeriodMs(), reader.getWorstReadPeriodMs());
            telemetry.addData("Failed reads", reader.getFailedReads());
        }
        telemetry.addData("Beam log", BallCountConfig.LOG_BEAMS ? "ON" : "off");
        telemetry.addLine();
        telemetry.addLine("RT intake | RB reverse | hold Y shoot feed");
        telemetry.addLine("Dpad up/down count +1/-1 | A count 0 | X beam log");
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

    /** Positions as BeamBreakPairCounter.snapshot() numbers them: front outer, front inner, back inner, back outer. */
    private static String beamText(BeamBreakData data, int index) {
        return data.isBlocked(index) ? "BLOCKED" : "clear";
    }
}
