package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class DecideBranchActionTest {

    enum Side { LEFT, RIGHT }

    /** Finishes after `ticks` updates and sets its result on the last one, like a real check would. */
    static class FakeCheck extends Action {
        private int ticksLeft;
        private final Object answer;

        FakeCheck(int ticks, Object answer) {
            this.ticksLeft = ticks;
            this.answer = answer;
        }

        @Override
        protected void update() {
            if (--ticksLeft <= 0) {
                if (answer != null) actionResult = new ActionResult<>(answer);
                isDone = true;
            }
        }
    }

    /** Counts how often it was updated; finishes after `ticks` updates. */
    static class Counter extends Action {
        int updates = 0;
        private final int ticks;

        Counter(String name, int ticks) {
            this.ticks = ticks;
            setName(name);
        }

        @Override
        protected void update() {
            updates++;
            if (updates >= ticks) isDone = true;
        }
    }

    private static int runUntilDone(KActionSet set, int maxTicks) {
        for (int i = 1; i <= maxTicks; i++) {
            if (set.updateCheckDone()) return i;
        }
        return -1;
    }

    private static boolean resultIs(Action check, Object value) {
        return check.getActionResult() != null && check.getActionResult().get() == value;
    }

    @Test
    public void runsMatchBranchAndDisablesOther() {
        FakeCheck check = new FakeCheck(3, Side.LEFT);
        Counter left = new Counter("left", 2);
        Counter right = new Counter("right", 2);
        DecideBranchAction branch = new DecideBranchAction(() -> resultIs(check, Side.LEFT), left, right);
        branch.setDependentActions(check);
        left.setDependentActions(branch);
        right.setDependentActions(branch);

        KActionSet set = new KActionSet();
        set.addAction(check, branch, left, right);

        assertTrue(runUntilDone(set, 50) > 0);
        assertSame(left, branch.getChosen());
        assertEquals(2, left.updates);
        assertEquals(0, right.updates);
        assertTrue(right.getIsDisabled());
        assertFalse(right.getIsDone());
    }

    @Test
    public void runsNoMatchBranchWhenPredicateFalse() {
        FakeCheck check = new FakeCheck(1, Side.RIGHT);
        Counter left = new Counter("left", 1);
        Counter right = new Counter("right", 1);
        DecideBranchAction branch = new DecideBranchAction(() -> resultIs(check, Side.LEFT), left, right);
        branch.setDependentActions(check);
        left.setDependentActions(branch);
        right.setDependentActions(branch);

        KActionSet set = new KActionSet();
        set.addAction(check, branch, left, right);

        assertTrue(runUntilDone(set, 50) > 0);
        assertSame(right, branch.getChosen());
        assertEquals(0, left.updates);
        assertTrue(left.getIsDisabled());
    }

    @Test
    public void predicateIsAskedWhenBranchRunsNotWhenBuilt() {
        FakeCheck check = new FakeCheck(5, Side.LEFT);
        Counter left = new Counter("left", 1);
        Counter right = new Counter("right", 1);
        // At construction the check has no result yet, so an eager predicate would pick right.
        DecideBranchAction branch = new DecideBranchAction(() -> resultIs(check, Side.LEFT), left, right);
        branch.setDependentActions(check);
        left.setDependentActions(branch);
        right.setDependentActions(branch);

        KActionSet set = new KActionSet();
        set.addAction(right, left, branch, check); // listed out of order on purpose

        assertTrue(runUntilDone(set, 50) > 0);
        assertSame(left, branch.getChosen());
        assertEquals(1, left.updates);
        assertEquals(0, right.updates);
    }

    @Test
    public void disablesWholeChainAfterSkippedBranch() {
        Counter left = new Counter("left", 1);
        Counter right = new Counter("right", 1);
        Counter afterRight = new Counter("afterRight", 1);
        Counter afterAfterRight = new Counter("afterAfterRight", 1);
        Counter afterLeft = new Counter("afterLeft", 1);
        DecideBranchAction branch = new DecideBranchAction(() -> true, left, right);
        left.setDependentActions(branch);
        right.setDependentActions(branch);
        afterRight.setDependentActions(right);
        afterAfterRight.setDependentActions(afterRight);
        afterLeft.setDependentActions(left);

        KActionSet set = new KActionSet();
        // Chain listed before what it depends on, to check propagation does not rely on order.
        set.addAction(afterAfterRight, afterRight, afterLeft, branch, left, right);

        assertTrue(runUntilDone(set, 50) > 0);
        assertTrue(right.getIsDisabled());
        assertTrue(afterRight.getIsDisabled());
        assertTrue(afterAfterRight.getIsDisabled());
        assertEquals(0, afterAfterRight.updates);
        assertFalse(afterLeft.getIsDisabled());
        assertEquals(1, afterLeft.updates);
    }

    @Test
    public void setFinishesOnceOnlyDisabledActionsRemain() {
        Counter left = new Counter("left", 1);
        Counter right = new Counter("right", 1);
        DecideBranchAction branch = new DecideBranchAction(() -> false, left, right);
        left.setDependentActions(branch);
        right.setDependentActions(branch);

        KActionSet set = new KActionSet();
        set.addAction(branch, left, right);

        assertTrue(runUntilDone(set, 5) > 0);
        assertTrue(set.getIsDone());
    }

    @Test
    public void nestedSetIsDisabledWithItsDependency() {
        Counter left = new Counter("left", 1);
        Counter right = new Counter("right", 1);
        DecideBranchAction branch = new DecideBranchAction(() -> true, left, right);
        left.setDependentActions(branch);
        right.setDependentActions(branch);

        Counter inner = new Counter("inner", 1);
        KActionSet afterRight = new KActionSet();
        afterRight.addAction(inner);
        afterRight.setDependentActions(right);

        KActionSet set = new KActionSet();
        set.addAction(branch, left, right, afterRight);

        assertTrue(runUntilDone(set, 50) > 0);
        assertTrue(afterRight.getIsDisabled());
        assertEquals(0, inner.updates);
    }
}
