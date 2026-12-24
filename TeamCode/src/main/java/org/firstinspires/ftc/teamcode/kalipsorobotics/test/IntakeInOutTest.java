package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;

/**
 * Runs both intake sides in or out. GP1:
 *   RT (hold) = intake IN, stopper closed the whole time
 *   LT (hold) = intake OUT, stopper stays where it is
 *   A         = open / close the stopper (ignored while RT is held)
 */
@TeleOp(name = "IntakeInOutTest", group = "Check")
public class IntakeInOutTest extends KOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        Intake intake = new Intake(opModeUtilities);
        Stopper stopper = new Stopper(opModeUtilities); // constructor closes it
        showControls();
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            boolean togglePressed = kGamePad1.isButtonAFirstPressed();
            String state;
            if (gamepad1.right_trigger > 0.1) {
                stopper.close(); // every loop, so the balls stay in
                intake.lower();
                intake.run(1.0);
                state = "IN";
            } else {
                if (togglePressed) {
                    if (isOpen(stopper)) {
                        stopper.close();
                    } else {
                        stopper.open();
                    }
                }
                if (gamepad1.left_trigger > 0.1) {
                    intake.lower();
                    intake.run(-1.0);
                    state = "OUT";
                } else {
                    intake.stop();
                    state = "stopped";
                }
            }
            intake.update();

            showControls();
            telemetry.addData("Intake", state);
            telemetry.addData("Stopper", isOpen(stopper) ? "OPEN" : "closed");
            telemetry.addData("RPS front / back", "%.1f / %.1f",
                    intake.getModule(IntakeSide.FRONT).getRPS(), intake.getModule(IntakeSide.BACK).getRPS());
            telemetry.update();
        }
        intake.stop();
        cleanupRobot();
    }

    private static boolean isOpen(Stopper stopper) {
        return stopper.getStopper().getTargetPosition() == ModuleConfig.STOPPER_SERVO_OPEN_POS;
    }

    private void showControls() {
        telemetry.addLine("RT (hold): intake IN, closes the stopper");
        telemetry.addLine("LT (hold): intake OUT");
        telemetry.addLine("A: open / close the stopper (not while RT is held)");
    }
}
