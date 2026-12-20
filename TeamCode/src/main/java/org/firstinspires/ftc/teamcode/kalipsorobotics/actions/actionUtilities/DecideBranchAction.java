package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import java.math.BigDecimal;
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

            boolean matched = resultsMatch(value, matchState);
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

    /**
     * Like Objects.equals, but numbers match by value whatever their type:
     * 1 (Integer), 1L (Long) and 1.0 (Double) all match each other.
     */
    static boolean resultsMatch(Object a, Object b) {
        if (a instanceof Number && b instanceof Number) {
            try {
                // toString keeps a float's 0.1f as "0.1", so it matches the double 0.1.
                return new BigDecimal(a.toString()).compareTo(new BigDecimal(b.toString())) == 0;
            } catch (NumberFormatException e) {
                // NaN or Infinity: no decimal form.
                return Double.compare(((Number) a).doubleValue(), ((Number) b).doubleValue()) == 0;
            }
        }
        return Objects.equals(a, b);
    }
}
