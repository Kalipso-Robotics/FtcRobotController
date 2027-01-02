package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Logging every waiting action on every loop made the auto's loop slow (2026-12-29: 1100 lines per second). */
public class KActionSetLogTest {

    /** Every log line about an action asks for its name, so this counts the lines. */
    private static class Named extends Action {
        int nameReads = 0;

        @Override
        public String getName() {
            nameReads++;
            return "named";
        }

        @Override
        protected void update() {
            hasStarted = true;
        }
    }

    private static void run(KActionSet set, int loops) {
        for (int i = 0; i < loops; i++) set.updateCheckDone();
    }

    @Test
    public void waitingAndRunningActionsAreLoggedOnce_notEveryLoop() {
        Named running = new Named();
        Named waiting = new Named();
        waiting.setDependentActions(running);
        KActionSet set = new KActionSet();
        set.addAction(running, waiting);

        run(set, 1);
        assertTrue("logged at first", running.nameReads > 0 && waiting.nameReads > 0);
        int runningReads = running.nameReads, waitingReads = waiting.nameReads;
        run(set, 100);
        assertEquals("running", runningReads, running.nameReads);
        assertEquals("waiting", waitingReads, waiting.nameReads);
    }

    @Test
    public void aChangeIsLogged() {
        Named first = new Named();
        Named second = new Named();
        Named waiting = new Named();
        waiting.setDependentActions(first, second);
        KActionSet set = new KActionSet();
        set.addAction(first, second, waiting);

        run(set, 5);
        int reads = waiting.nameReads;
        first.setIsDone(true);
        run(set, 5);
        assertTrue("now blocked by only one", waiting.nameReads > reads);
        reads = waiting.nameReads;
        second.setIsDone(true);
        run(set, 5);
        assertTrue("now running", waiting.nameReads > reads);
    }
}
