//package org.firstinspires.ftc.teamcode.kalipsorobotics.test;
//
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//
//import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
//import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
//import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
//import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
//import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
//import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
//import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
//
///**
// * Flower arm check with the real auto actions. GP1:
// *   dpad up   = FlowerRaise
// *   dpad down = FlowerLower (1 s interlock timeout)
// * Each fires once per press (first-pressed edge), so holding the button does not restart the action.
// * The flower's intake side is lowered at START, since the interlock refuses FlowerLower while that side is up.
// * The arm must be up by hand at init (no position feedback, see FlowerMech).
// */
//@TeleOp(name = "FlowerTest", group = "Test")
//public class FlowerTest extends KOpMode {
//    public static final String TAG = "Test_Flower";
//    private static final double LOWER_TIMEOUT_MS = 1000;
//
//    @Override
//    public void runOpMode() throws InterruptedException {
//        initializeRobot();
//        Intake intake = new Intake(opModeUtilities);
//        FlowerMech flower = intake.getFlower();
//        IntakeModule flowerSide = intake.getModule(ModuleConfig.FLOWER_SIDE);
//        Action running = null;
//
//        telemetry.addLine("FlowerTest: dpad up = raise, dpad down = lower. Arm must be UP by hand. Press START.");
//        telemetry.update();
//        waitForStart();
//
//        flowerSide.lower(); // interlock: flower may only go down while its side is down
//
//        while (opModeIsActive()) {
//            opModeUtilities.clearBulkCache();
//
//            Action next = null;
//            if (kGamePad1.isDpadUpFirstPressed()) {
//                next = new FlowerRaise(flower);
//                next.setName("flowerRaise");
//            } else if (kGamePad1.isDpadDownFirstPressed()) {
//                next = new FlowerLower(flower, LOWER_TIMEOUT_MS);
//                next.setName("flowerLower");
//            }
//            if (next != null) {
//                running = next;
//                String name = next.getName();
//                KLog.d(TAG, () -> "event=start action=" + name);
//                setLastIntakeAction(next);
//            }
//
//            intake.update();
//            updateActions();
//
//            telemetry.addLine("dpad up = FlowerRaise | dpad down = FlowerLower");
//            telemetry.addData("action", running == null ? "none yet"
//                    : running.getName() + "  " + (running.getIsDone() ? "DONE" : "running"));
//            telemetry.addData("flower", "%s  power %.2f  %s",
//                    flower.isDown() ? "DOWN" : flower.isUp() ? "UP" : "moving",
//                    flower.getPower(), flower.isMoving() ? "(timed move)" : "");
//            telemetry.addData("flower side " + flowerSide.getSide(), "pivot %.3f  %s",
//                    flowerSide.getPivotPosition(), flowerSide.isDown() ? "DOWN" : flowerSide.isUp() ? "UP" : "moving");
//            telemetry.update();
//        }
//        intake.stop();
//        cleanupRobot();
//    }
//}
