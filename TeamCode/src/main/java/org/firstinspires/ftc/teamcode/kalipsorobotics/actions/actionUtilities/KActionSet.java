package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.IdentityHashMap;
import java.util.Map;

public class KActionSet extends Action {

    ArrayList<Action> actions = new ArrayList<>();

    public void addAction(Action... actions) {
        Collections.addAll(this.actions, actions);
    }
    boolean hasInitialized = false;

    // Only changes are logged: a line per action on every loop made the auto's loop slow (2026-12-29: 1100 lines per second).
    private static final int RUNNING = 0; // else: how many actions it still waits for
    private final Map<Action, Integer> loggedStates = new IdentityHashMap<>();
    private int[] loggedCounts = null;

    public void initActions(){

    }

    @Override
    public void update() {
        if (!hasInitialized) {
            initActions();
            hasInitialized = true;
        }

        beforeUpdate();

        disableDependentsOfDisabled();

        int totalActions = 0;
        int executedActions = 0;
        int completedActions = 0;
        int blockedActions = 0;
        int disabledActions = 0;

        for (Action a : actions) {
            if (a != null) {
                totalActions++;
                if (a.getIsDone()) {
                    completedActions++;
                } else if (a.getIsDisabled()) {
                    disabledActions++;
                } else if (a.dependentActionsDone()) {
                    if (stateChanged(a, RUNNING)) {
                        KLog.d("ActionSet", () -> String.format("[%s] Executing action: [%s]",
                            getName() != null ? getName() : "unnamed",
                            a.getName() != null ? a.getName() : "unnamed"));
                    }
                    a.updateCheckDone();
                    executedActions++;
                } else {
                    blockedActions++;
                    if (stateChanged(a, countBlocking(a))) {
                        KLog.d("ActionSet", () -> String.format("[%s] Skipping action [%s] - blocked by: [%s]",
                            getName() != null ? getName() : "unnamed",
                            a.getName() != null ? a.getName() : "unnamed",
                            blockingNames(a)));
                    }
                }
            }
        }
        // An action run above (e.g. a DecideBranchAction) may have disabled another one this tick.
        disableDependentsOfDisabled();

        afterUpdate();
        int[] counts = {totalActions, completedActions, executedActions, blockedActions, disabledActions};
        if (Arrays.equals(counts, loggedCounts)) return;
        loggedCounts = counts;
        final int finalTotal = totalActions;
        final int finalCompleted = completedActions;
        final int finalExecuted = executedActions;
        final int finalBlocked = blockedActions;
        final int finalDisabled = disabledActions;
        KLog.d("ActionSet", () -> String.format("[%s] Status: %d total, %d completed, %d executed, %d blocked, %d disabled",
            getName() != null ? getName() : "unnamed",
            finalTotal, finalCompleted, finalExecuted, finalBlocked, finalDisabled));
    }

    /** True the first time, and whenever the action's state is not the one we logged last. */
    private boolean stateChanged(Action a, int state) {
        Integer last = loggedStates.put(a, state);
        return last == null || last != state;
    }

    private static int countBlocking(Action a) {
        int count = 0;
        for (Action dep : a.getDependentActions()) {
            if (dep != null && !dep.getIsDone()) count++;
        }
        return count;
    }

    private static String blockingNames(Action a) {
        StringBuilder blocking = new StringBuilder();
        for (Action dep : a.getDependentActions()) {
            if (dep != null && !dep.getIsDone()) {
                if (blocking.length() > 0) blocking.append(", ");
                blocking.append(dep.getName() != null ? dep.getName() : "unnamed");
            }
        }
        return blocking.toString();
    }

    /**
     * Disables every unfinished action in this set that depends on a disabled action, directly or
     * through other actions, since it would otherwise wait forever. Repeats until nothing changes,
     * so the order actions were added in does not matter.
     */
    private void disableDependentsOfDisabled() {
        boolean changed = true;
        while (changed) {
            changed = false;
            for (Action a : actions) {
                if (a == null || a.getIsDone() || a.getIsDisabled()) {
                    continue;
                }
                for (Action dep : a.getDependentActions()) {
                    if (dep != null && dep.getIsDisabled() && !dep.getIsDone()) {
                        KLog.d("ActionSet", () -> String.format("[%s] Disabling [%s] - depends on disabled [%s]",
                            getName() != null ? getName() : "unnamed",
                            a.getName() != null ? a.getName() : "unnamed",
                            dep.getName() != null ? dep.getName() : "unnamed"));
                        a.setDisabled(true);
                        changed = true;
                        break;
                    }
                }
            }
        }
    }

    // this is a hook to open up update to other code
    protected void beforeUpdate() {

    }

    protected void afterUpdate() {

    }

    @Override
    public boolean updateCheckDone() {
        if (isDone) {
            KLog.d("action set log", () -> "done for " + name);
            return true;
        }

        if (disabled) {
            return false;
        }

        // Respect this set's own dependencies even when it is run top-level (not inside a parent set
        // that would otherwise check them first).
        if (!dependentActionsDone()) {
            return false;
        }

        update();
        return isUpdateDone();
    }

    @Override
    protected boolean isUpdateDone() {
        if(isDone) {
            return isDone;
        }
        // Disabled actions will never run, so the set is done once everything else is.
        for (Action a : actions) {
            if (a != null && !a.getIsDone() && !a.getIsDisabled()) {
                isDone = false;
                return isDone;
            }
        }
        isDone = true;
        return isDone;
    }

    public void printWithDependentActions() {
        KLog.d("action dependencies", "Start Action Set");
        super.printWithDependentActions();

        for (Action a : actions) {
            if (a != null) {
                a.printWithDependentActions();
            }
        }
        KLog.d("action dependencies", "End Action Set");

    }

    public void clear() {
        actions.clear();
    }

}
