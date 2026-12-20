package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import java.util.function.BooleanSupplier;

/**
 * When it runs, asks predicate once and disables the branch that was not chosen:
 * noMatchAction if predicate is true, matchAction if it is false.
 *
 * This action does not run either branch. Add both branches to the same KActionSet and make
 * them depend on this action, so neither starts before the choice is made. The set then
 * disables everything that depends on the disabled branch too.
 *
 * To decide on a check's result, make this action depend on the check, so the predicate is
 * only asked after the check has finished.
 */
public class DecideBranchAction extends Action {

    private final BooleanSupplier predicate;
    private final Action matchAction;
    private final Action noMatchAction;

    private Action toRun = null;

    public DecideBranchAction(BooleanSupplier predicate, Action matchAction, Action noMatchAction) {
        this.predicate = predicate;
        this.matchAction = matchAction;
        this.noMatchAction = noMatchAction;
    }

    public Action getChosen() {
        return toRun;
    }

    @Override
    protected void update() {
        if (isDone) return;

        // Ask now, not in the constructor: the answer is only known once the auto is running.
        boolean matched = predicate.getAsBoolean();
        Action skipped;
        if (matched) {
            toRun = matchAction;
            skipped = noMatchAction;
        } else {
            toRun = noMatchAction;
            skipped = matchAction;
        }
        if (skipped != null) {
            skipped.setDisabled(true);
        }

        hasStarted = true;
        KLog.d("DecideBranch", () -> "[" + getName() + "] -> " + (matched ? "match" : "noMatch"));

        isDone = true;
    }
}
