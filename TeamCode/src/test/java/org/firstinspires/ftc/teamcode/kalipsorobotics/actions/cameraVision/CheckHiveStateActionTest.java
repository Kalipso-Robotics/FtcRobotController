package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction.Cell;
import org.junit.Before;
import org.junit.Test;

/** WaitForHiveAction only reads SharedData, so the tests set SharedData by hand the way vision would. */
public class CheckHiveStateActionTest {

    @Before
    public void reset() {
        SharedData.resetHiveState(Cell.A);
    }

    @Test
    public void untilSettled_needsAReadingAfterItStarted() {
        SharedData.setHiveReadingNanos(System.nanoTime()); // an old reading, from before the wait
        CheckHiveStateAction wait = CheckHiveStateAction.untilSettled(Cell.B, 5000);

        assertFalse("not tipping, but vision has not looked yet", wait.updateCheckDone());
        assertEquals("the wait tells vision where the camera points", Cell.B, SharedData.getHiveLookCell());

        SharedData.setHiveReadingNanos(System.nanoTime() + 1); // vision answered
        assertTrue(wait.updateCheckDone());
        assertFalse(wait.timedOut());
        assertNull("look is over", SharedData.getHiveLookCell());
    }

    @Test
    public void untilSettled_waitsOutATip() {
        CheckHiveStateAction wait = CheckHiveStateAction.untilSettled(Cell.B, 5000);
        wait.updateCheckDone();
        SharedData.setHiveTipping(true);
        SharedData.setHiveReadingNanos(System.nanoTime() + 1);
        assertFalse(wait.updateCheckDone());

        SharedData.setHiveTipping(false);
        assertTrue(wait.updateCheckDone());
    }

    @Test
    public void untilKnown_endsTheMomentATipIsSeen() {
        CheckHiveStateAction look = CheckHiveStateAction.untilKnown(Cell.B, 5000);
        assertFalse("vision has not looked yet", look.updateCheckDone());

        SharedData.setHiveTipping(true); // vision saw B tip: it already says A, where the swing ends
        SharedData.setHiveUpCell(Cell.A, SharedData.HiveUpCellSource.TIP);
        assertTrue("go now, wait out the swing later", look.updateCheckDone());
        assertFalse(look.timedOut());
    }

    @Test
    public void untilKnown_endsOnAFreshAnswer() {
        CheckHiveStateAction look = CheckHiveStateAction.untilKnown(Cell.B, 5000);
        assertFalse(look.updateCheckDone());
        SharedData.setHiveReadingNanos(System.nanoTime() + 1);
        assertTrue(look.updateCheckDone());
    }

    @Test
    public void untilUp_waitsForThatCellAndNoTipping() {
        CheckHiveStateAction wait = CheckHiveStateAction.untilUp(Cell.B, 5000);
        assertFalse("A is still up", wait.updateCheckDone());

        SharedData.setHiveTipping(true); // partner tipped A: vision already says B, mid-swing
        SharedData.setHiveUpCell(Cell.B, SharedData.HiveUpCellSource.TIP);
        assertFalse("still swinging", wait.updateCheckDone());

        SharedData.setHiveTipping(false);
        assertTrue(wait.updateCheckDone());
        assertFalse(wait.timedOut());
    }

    @Test
    public void tipEndsAt_beatsVisionsGuessOnlyWhileTipping() {
        CheckHiveStateAction look = CheckHiveStateAction.untilKnown(Cell.A, 5000).setTipEndsAt(Cell.A);
        SharedData.setHiveUpCell(Cell.B, SharedData.HiveUpCellSource.TIP);
        SharedData.setHiveTipping(true);
        assertTrue(look.updateCheckDone());
        assertEquals(Cell.A, look.getActionResult().get());

        SharedData.setHiveTipping(false);
        look = CheckHiveStateAction.untilKnown(Cell.A, 5000).setTipEndsAt(Cell.A);
        assertFalse(look.updateCheckDone());
        SharedData.setHiveReadingNanos(System.nanoTime() + 1);
        assertTrue(look.updateCheckDone());
        assertEquals("not tipping: what vision sees counts", Cell.B, look.getActionResult().get());
    }

    @Test
    public void secondLook_isSkippedOnlyWhenTheFirstSawTheCellUp() {
        for (Cell seen : Cell.values()) {
            SharedData.resetHiveState(seen);
            CheckHiveStateAction first = CheckHiveStateAction.untilKnown(Cell.A, 5000);
            first.updateCheckDone();
            SharedData.setHiveReadingNanos(System.nanoTime() + 1);
            assertTrue(first.updateCheckDone());

            SharedData.setHiveUpCell(Cell.B, SharedData.HiveUpCellSource.SEEN); // no tags seen during the drive
            CheckHiveStateAction second = CheckHiveStateAction.untilUp(Cell.A, 5000).setSkipIfSeenUpBy(first);
            assertEquals("first look saw " + seen, seen == Cell.A, second.updateCheckDone());
            if (seen == Cell.A) assertEquals(Cell.A, second.getActionResult().get());
        }
    }

    @Test
    public void timeout_endsTheWait() throws InterruptedException {
        CheckHiveStateAction wait = CheckHiveStateAction.untilUp(Cell.B, 30);
        assertFalse(wait.updateCheckDone());
        Thread.sleep(50);
        assertTrue(wait.updateCheckDone());
        assertTrue(wait.timedOut());
        assertEquals("the auto goes on with vision's best answer", Cell.A, SharedData.getHiveUpCell());
        assertNull(SharedData.getHiveLookCell());
    }
}
