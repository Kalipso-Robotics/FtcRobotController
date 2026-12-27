package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;

/**
 * Moves the Flower arm and the Flower's intake side (ModuleConfig.FLOWER_SIDE) together: two KServoAutoActions with the same
 * wait, so both start moving at the same time. Done when both servos are there (KServoAutoAction's own timing).
 * (Replaces FlowerLower and FlowerRaise.)
 *
 *   new FlowerMoveAction(intake, waitBeforeMoveMS, armPos)
 *
 *   armPos = FlowerMech.DOWN_POS or HOVER_POS -> LOWER: that intake lifted to its IntakeConfig.INTAKE_FLOWER_LIFT_SIDE_...
 *   anything else (e.g. FlowerMech.UP_POS)    -> RAISE: that intake back down to its IntakeConfig.PIVOT_DOWN_POS_SIDE_...
 *
 * The intake pivot is moved directly (IntakeModule.getPivot()), so the side's Flower interlock is not checked here.
 */
public class FlowerMoveAction extends KActionSet {

    /**
     * @param intake           the robot's intake (the Flower arm and its intake side come from it)
     * @param waitBeforeMoveMS wait this long after the action starts, then move both (0 = right away)
     * @param armPos           Flower arm servo position: DOWN_POS / HOVER_POS lower, anything else raises
     */
    public FlowerMoveAction(Intake intake, double waitBeforeMoveMS, double armPos) {
        boolean flowerLowering = (armPos == FlowerMech.DOWN_POS) || (armPos == FlowerMech.HOVER_POS);
        boolean onFront = ModuleConfig.FLOWER_SIDE == IntakeSide.FRONT;
        double liftPos = onFront ? IntakeConfig.INTAKE_FLOWER_LIFT_SIDE_FRONT : IntakeConfig.INTAKE_FLOWER_LIFT_SIDE_BACK;
        double downPos = onFront ? IntakeConfig.PIVOT_DOWN_POS_SIDE_FRONT : IntakeConfig.PIVOT_DOWN_POS_SIDE_BACK;
        double intakePos = flowerLowering ? liftPos : downPos;

        // The Flower arm.
        KServoAutoAction moveArm = new KServoAutoAction(intake.getFlower().getServo(), armPos, waitBeforeMoveMS);
        moveArm.setName("moveArm");
        this.addAction(moveArm);

        // The Flower's intake side, same wait, so it moves together with the arm.
        KServoAutoAction moveIntake = new KServoAutoAction(intake.getModule(ModuleConfig.FLOWER_SIDE).getPivot(), intakePos, waitBeforeMoveMS);
        moveIntake.setName("moveIntake");
        this.addAction(moveIntake);
    }
}
