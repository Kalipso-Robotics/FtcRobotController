package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;

/**
 * Moves the "flowerPivot" servo directly: no Intake, no actions, no interlock. Make sure the flower's intake side
 * is down (or the arm is clear) before sending it down. GP1, one command per press (KGamePad first-pressed):
 *   A / B          = FlowerMech.UP_POS / DOWN_POS
 *   X              = FlowerMech.LIFT_POS
 *   dpad up / down = nudge +/- POS_STEP
 */
@TeleOp(name = "FlowerServoTest", group = "Check")
public class FlowerServoTest extends KOpMode {
    public static final String TAG = "Test_FlowerServo";
    private static final double POS_STEP = 0.01;

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        Servo flower = hardwareMap.servo.get("flowerPivot");
        double target = FlowerMech.UP_POS;

        telemetry.addLine("FlowerServoTest: A up | B down | X lift | dpad up/down nudge. Press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            Double next = null;
            if (kGamePad1.isButtonAFirstPressed()) {
                next = FlowerMech.UP_POS;
            } else if (kGamePad1.isButtonBFirstPressed()) {
                next = FlowerMech.DOWN_POS;
            } else if (kGamePad1.isButtonXFirstPressed()) {
                next = FlowerMech.HOVER_POS;
            } else if (kGamePad1.isDpadUpFirstPressed()) {
                next = MathFunctions.clamp(target + POS_STEP, 0, 1);
            } else if (kGamePad1.isDpadDownFirstPressed()) {
                next = MathFunctions.clamp(target - POS_STEP, 0, 1);
            }

            if (next != null) {
                target = next;
                flower.setPosition(target);
                double pos = target;
                KLog.d(TAG, () -> String.format("event=set pos=%.3f", pos));
            }

            telemetry.addLine("A up | B down | X lift | dpad up/down nudge " + POS_STEP);
            telemetry.addData("flower target", "%.3f", target);
            telemetry.addData("FlowerMech", "UP %.3f  LIFT %.3f  DOWN %.3f",
                    FlowerMech.UP_POS, FlowerMech.HOVER_POS, FlowerMech.DOWN_POS);
            telemetry.update();
        }
        cleanupRobot();
    }
}
