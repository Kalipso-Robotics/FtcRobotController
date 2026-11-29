package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

/**
 * Runs one of two actions, picked when it starts by which end of the Hive the robot is on (y vs the field center).
 * For a move that follows a Hive check (PickByHiveAction): that one ends at either end, so the next move is built
 * (and planned during init) from both, and this picks the one that starts where the robot really is.
 */
public class PickBySideAction extends Action {
    private final Action whenLowY;
    private final Action whenHighY;
    private Action chosen = null;

    public PickBySideAction(Action whenLowY, Action whenHighY) {
        this.whenLowY = whenLowY;
        this.whenHighY = whenHighY;
    }

    public Action getChosen() {
        return chosen;
    }

    @Override
    protected void update() {
        if (isDone) return;
        if (chosen == null) {
            double y = SharedData.getOdometryWheelIMUPosition().getY();
            chosen = y >= FieldConfig.FIELD_MM / 2 ? whenHighY : whenLowY;
            KLog.d("PickBySide", () -> "[" + getName() + "] robot y=" + Math.round(y) + " -> " + chosen.getName());
        }
        isDone = chosen.updateCheckDone();
    }
}
