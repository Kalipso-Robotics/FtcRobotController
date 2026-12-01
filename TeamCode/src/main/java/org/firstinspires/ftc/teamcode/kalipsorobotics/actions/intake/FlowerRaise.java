package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;

/** Raises the Flower arm to FlowerMech.UP_POS; done when the servo has had time to get there (KServo.isDone()). */
public class FlowerRaise extends Action {
    public static final String TAG = "Intaking_FlowerRaise";

    private final KServo servo;

    public FlowerRaise(Intake intake) {
        this.servo = intake.getFlower().getServo();
    }

    @Override
    protected void update() {
        if (isDone) {
            return;
        }
        if (!hasStarted) {
            hasStarted = true;
            KLog.d(TAG, () -> "name=" + getName() + " event=start");
        }
        servo.setTargetPosition(FlowerMech.UP_POS);
        if (servo.isDone()) {
            isDone = true;
            KLog.d(TAG, () -> "name=" + getName() + " event=done");
        }
    }
}
