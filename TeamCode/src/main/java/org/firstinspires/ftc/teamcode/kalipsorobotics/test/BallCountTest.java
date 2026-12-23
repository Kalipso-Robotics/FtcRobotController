package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;

/**
 * Bring-up and tuning for the balls counter. Does not drive and does not spin the shooter.
 * First roll one ball by hand through each intake: the beams must go [X...] [XX..] [.X..] [....] on the front and
 * [...X] [..XX] [..X.] [....] on the back. Wrong end or order: fix DEVICE_NAMES. X when clear: flip BLOCKED_IS_LOW.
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
        telemetry.addData("Balls", ballCountAction.getTelemetryLine());
        if (ballCountAction.isAvailable()) {
            telemetry.addData("Read every", "%.1f ms, worst %.0f ms, failed %d", ballCountAction.getReader().getReadPeriodMs(),
                    ballCountAction.getReader().getWorstReadPeriodMs(), ballCountAction.getReader().getFailedReads());
        }
        telemetry.addData("Logging beams (X)", BallCountConfig.LOG_BEAMS);
        telemetry.update();
    }
}
