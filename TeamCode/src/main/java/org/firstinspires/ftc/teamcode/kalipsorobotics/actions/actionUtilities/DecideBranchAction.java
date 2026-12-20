package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import java.util.Objects;

/**
 * Waits for toCheck to finish, then compares its actionResult to matchState and runs
 * matchAction if they're equal, otherwise noMatchAction. The choice is made once and kept.
 *
 * toCheck is not run by this action: it still has to be updated by whatever runs it
 * (e.g. the same KActionSet).
 */
public class DecideBranchAction<T> extends Action {

    private final Action toCheck;
    private final T matchState;
    private final Action matchAction;
    private final Action noMatchAction;

    private Action toRun = null;

    public DecideBranchAction(Action toCheck, T matchState, Action matchAction, Action noMatchAction) {
        this.toCheck = toCheck;
        this.matchState = matchState;
        this.matchAction = matchAction;
        this.noMatchAction = noMatchAction;
    }

    public Action getChosen() {
        return toRun;
    }

    @Override
    protected void update() {
        if (isDone) return;

        if (toRun == null) {
            // The result isn't known until the check finishes.
            if (!toCheck.getIsDone()) return;

            // Read the result now, not in the constructor: toCheck sets it while it runs.
            ActionResult<?> result = toCheck.actionResult;
            Object value = result == null ? null : result.get();

            boolean matched = Objects.equals(value, matchState);
            if (matched) {
                toRun = matchAction;
            } else {
                toRun = noMatchAction;
            }

            hasStarted = true;

            KLog.d("DecideBranch", () -> "[" + getName() + "] result=" + value
                    + " match=" + matchState + " -> " + (matched ? "match" : "noMatch"));
        }

        isDone = toRun == null || toRun.updateCheckDone();
    }
}
