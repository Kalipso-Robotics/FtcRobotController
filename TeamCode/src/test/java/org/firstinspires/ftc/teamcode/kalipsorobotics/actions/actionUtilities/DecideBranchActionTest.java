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

    @Test
    public void runsMatchBranchWhenResultMatches() {
        FakeCheck check = new FakeCheck(3, Side.LEFT);
        Counter left = new Counter("left", 2);
        Counter right = new Counter("right", 2);
        DecideBranchAction<Side> branch = new DecideBranchAction<>(check, Side.LEFT, left, right);

        KActionSet set = new KActionSet();
        set.addAction(check, branch);

        assertTrue(runUntilDone(set, 50) > 0);
        assertSame(left, branch.getChosen());
        assertEquals(2, left.updates);
        assertEquals(0, right.updates);
    }

    @Test
    public void runsNoMatchBranchWhenResultDiffers() {
        FakeCheck check = new FakeCheck(1, Side.RIGHT);
        Counter left = new Counter("left", 1);
        Counter right = new Counter("right", 1);
        DecideBranchAction<Side> branch = new DecideBranchAction<>(check, Side.LEFT, left, right);

        KActionSet set = new KActionSet();
        set.addAction(check, branch);

        assertTrue(runUntilDone(set, 50) > 0);
        assertSame(right, branch.getChosen());
        assertEquals(0, left.updates);
    }

    @Test
    public void waitsForCheckEvenWhenBranchIsListedFirst() {
        FakeCheck check = new FakeCheck(5, Side.LEFT);
        Counter left = new Counter("left", 1);
        Counter right = new Counter("right", 1);
        DecideBranchAction<Side> branch = new DecideBranchAction<>(check, Side.LEFT, left, right);

        KActionSet set = new KActionSet();
        set.addAction(branch, check); // branch before check

        assertTrue(runUntilDone(set, 50) > 0);
        assertSame(left, branch.getChosen());
    }

    @Test
    public void stringsCompareByValueNotIdentity() {
        FakeCheck check = new FakeCheck(1, new String("A"));
        Counter yes = new Counter("yes", 1);
        Counter no = new Counter("no", 1);
        DecideBranchAction<String> branch = new DecideBranchAction<>(check, "A", yes, no);

        KActionSet set = new KActionSet();
        set.addAction(check, branch);

        runUntilDone(set, 50);
        assertSame(yes, branch.getChosen());
    }

    @Test
    public void noResultSetTakesNoMatchBranch() {
        FakeCheck check = new FakeCheck(1, null);
        Counter yes = new Counter("yes", 1);
        Counter no = new Counter("no", 1);
        DecideBranchAction<Side> branch = new DecideBranchAction<>(check, Side.LEFT, yes, no);

        KActionSet set = new KActionSet();
        set.addAction(check, branch);

        runUntilDone(set, 50);
        assertSame(no, branch.getChosen());
    }

    @Test
    public void hangsIfNothingRunsTheCheck() {
        FakeCheck check = new FakeCheck(1, Side.LEFT);
        DecideBranchAction<Side> branch =
                new DecideBranchAction<>(check, Side.LEFT, new Counter("l", 1), new Counter("r", 1));

        KActionSet set = new KActionSet();
        set.addAction(branch); // check forgotten

        assertEquals(-1, runUntilDone(set, 50));
        assertFalse(branch.getIsDone());
    }

    @Test
    public void numbersMatchAcrossTypes() {
        assertTrue(DecideBranchAction.resultsMatch(1L, 1));
        assertTrue(DecideBranchAction.resultsMatch(1.0, 1));
        assertTrue(DecideBranchAction.resultsMatch(0.1f, 0.1));
        assertTrue(DecideBranchAction.resultsMatch((short) 3, 3L));
        assertFalse(DecideBranchAction.resultsMatch(1.5, 1));
        assertFalse(DecideBranchAction.resultsMatch(2, 1L));
        assertTrue(DecideBranchAction.resultsMatch(Double.NaN, Double.NaN));
        assertFalse(DecideBranchAction.resultsMatch(Double.POSITIVE_INFINITY, 1));
        assertFalse(DecideBranchAction.resultsMatch(1, "1"));
        assertTrue(DecideBranchAction.resultsMatch(null, null));
        assertFalse(DecideBranchAction.resultsMatch(null, 0));
    }

    @Test
    public void longResultMatchesIntegerMatchState() {
        FakeCheck check = new FakeCheck(1, 2L);
        Counter yes = new Counter("yes", 1);
        Counter no = new Counter("no", 1);
        DecideBranchAction<Integer> branch = new DecideBranchAction<>(check, 2, yes, no);

        KActionSet set = new KActionSet();
        set.addAction(check, branch);

        runUntilDone(set, 50);
        assertSame(yes, branch.getChosen());
    }
}
