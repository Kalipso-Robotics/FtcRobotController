package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;

/**
 * Lowers the Flower arm to FlowerMech.DOWN_POS; done when the servo has had time to get there (KServo.isDone()).
 * Interlock: refused while the Flower's intake side (ModuleConfig.FLOWER_SIDE) is not down. The action then
 * finishes at once without moving and wasBlocked() returns true.
 */
public class FlowerLower extends Action {
    public static final String TAG = "Intaking_FlowerLower";

    private final KServo servo;
    private final IntakeModule side;
    private boolean wasBlocked = false;

    public FlowerLower(Intake intake) {
        this.servo = intake.getFlower().getServo();
        this.side = intake.getModule(ModuleConfig.FLOWER_SIDE);
    }

    public boolean wasBlocked() {
        return wasBlocked;
    }

    @Override
    protected void update() {
        if (isDone) {
            return;
        }
        if (!hasStarted) {
            hasStarted = true;
            if (!side.isDown()) {
                wasBlocked = true;
                isDone = true;
                KLog.e(TAG, "name=" + getName() + " event=blocked reason=intakeUp");
                return;
            }
            KLog.d(TAG, () -> "name=" + getName() + " event=start");
        }
        servo.setTargetPosition(FlowerMech.DOWN_POS);
        if (servo.isDone()) {
            isDone = true;
            KLog.d(TAG, () -> "name=" + getName() + " event=done");
        }
    }
}
