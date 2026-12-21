package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import java.util.ArrayList;
import java.util.Collections;

public class KActionSet extends Action {

    ArrayList<Action> actions = new ArrayList<>();

    public void addAction(Action... actions) {
        Collections.addAll(this.actions, actions);
    }
    boolean hasInitialized = false;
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
                    KLog.d("ActionSet", () -> String.format("[%s] Executing action: [%s]",
                        getName() != null ? getName() : "unnamed",
                        a.getName() != null ? a.getName() : "unnamed"));
                    a.updateCheckDone();
                    executedActions++;
                } else {
                    blockedActions++;
                    // Find which dependencies are blocking
                    StringBuilder blocking = new StringBuilder();
                    for (Action dep : a.getDependentActions()) {
                        if (dep != null && !dep.getIsDone()) {
                            if (blocking.length() > 0) blocking.append(", ");
                            blocking.append(dep.getName() != null ? dep.getName() : "unnamed");
                        }
                    }
                    KLog.d("ActionSet", () -> String.format("[%s] Skipping action [%s] - blocked by: [%s]",
                        getName() != null ? getName() : "unnamed",
                        a.getName() != null ? a.getName() : "unnamed",
                            blocking));
                }
            }
        }
        // An action run above (e.g. a DecideBranchAction) may have disabled another one this tick.
        disableDependentsOfDisabled();

        afterUpdate();
        final int finalTotal = totalActions;
        final int finalCompleted = completedActions;
        final int finalExecuted = executedActions;
        final int finalBlocked = blockedActions;
        final int finalDisabled = disabledActions;
        KLog.d("ActionSet", () -> String.format("[%s] Status: %d total, %d completed, %d executed, %d blocked, %d disabled",
            getName() != null ? getName() : "unnamed",
            finalTotal, finalCompleted, finalExecuted, finalBlocked, finalDisabled));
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
