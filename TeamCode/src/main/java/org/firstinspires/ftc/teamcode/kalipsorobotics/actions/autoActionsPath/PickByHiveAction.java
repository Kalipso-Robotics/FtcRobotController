package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction.Cell;

/**
 * Runs one of two actions, picked when it starts by SharedData.getHiveUpCell() (pattern: PickBySideAction). Vision
 * keeps that at its best answer, so this never looks at tags or tipping. Put a WaitForHiveAction in front of it to
 * give vision time to look. Both actions are built (and their paths planned) during init.
 */
public class PickByHiveAction extends Action {
    public static final String TAG = "Auto_PickByHive";

    private final Cell cell;
    private final Action whenUp;
    private final Action whenDown;
    private Action chosen = null;

    /** whenUp runs if this Cell is up, whenDown otherwise. Nothing known at all (no vision, no assumption) counts as up. */
    public PickByHiveAction(Cell cell, Action whenUp, Action whenDown) {
        this.cell = cell;
        this.whenUp = whenUp;
        this.whenDown = whenDown;
    }

    public Action getChosen() {
        return chosen;
    }

    @Override
    protected void update() {
        if (isDone) return;
        if (chosen == null) {
            Cell up = SharedData.getHiveUpCell();
            chosen = up == null || up == cell ? whenUp : whenDown;
            KLog.d(TAG, () -> "name=" + getName() + " event=picked cell=" + cell + " upCell=" + up
                    + " source=" + SharedData.getHiveUpCellSource() + " tipping=" + SharedData.isHiveTipping()
                    + " chosen=" + chosen.getName());
        }
        isDone = chosen.updateCheckDone();
    }
}
