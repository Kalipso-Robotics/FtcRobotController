package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Front beams: '.' clear, 'O' outer only, 'B' both, 'I' inner only. One read every 10 ms. */
public class BallCountTrackerTest {
    private final BallCountTracker tracker = new BallCountTracker();
    private double timeMs = 0;

    private void beams(String reads, double direction, boolean stopperOpen) {
        for (char c : reads.toCharArray()) {
            tracker.update(c == 'O' || c == 'B', c == 'I' || c == 'B', direction, false, false, direction, stopperOpen, timeMs += 10);
        }
    }

    private void wait(double ms, double direction, boolean stopperOpen) {
        for (int i = 0; i < ms / 10; i++) {
            beams(".", direction, stopperOpen);
        }
    }

    private void intake(int balls) {
        for (int i = 0; i < balls; i++) {
            beams("OBI.", 1, false);
        }
        wait(300, 0, false);
    }

    @Test
    public void intakeReverseShootReload() {
        intake(4);
        beams("IBO.", -1, false);
        assertEquals(3, tracker.getCount());
        wait(1200, 1, true);
        assertEquals("the count only drops once the stopper closes", 3, tracker.getCount());
        wait(20, 0, false);
        assertEquals(0, tracker.getCount());
        assertFalse(tracker.isEstimated());
        intake(2);
        assertEquals(2, tracker.getCount());
        assertEquals(1, tracker.getShots());
    }

    @Test
    public void partialShotTakesOffHalf_thenFullShotClears() {
        intake(4);
        wait(200, 1, true); // PARTIAL_SHOOT_MS
        wait(20, 0, false);
        assertEquals(2, tracker.getCount());
        assertTrue(tracker.isEstimated());
        wait(600, 1, true);
        wait(20, 0, false);
        assertEquals(0, tracker.getCount());
        assertFalse(tracker.isEstimated());
    }

    @Test
    public void openStopperWithoutFeedingIsNotAShot() {
        intake(3);
        wait(2000, 0, true);  // TeleOp opens it before START
        wait(2000, -1, true); // or reversing
        wait(20, 0, false);
        assertEquals(3, tracker.getCount());
        assertEquals(0, tracker.getShots());
    }

    @Test
    public void shotCancelledRightAfterOpening() {
        intake(4);
        wait(30, 1, true);
        wait(20, 0, false);
        assertEquals(4, tracker.getCount());
    }

    @Test
    public void ballThatJustCameInSurvivesTheShot() {
        intake(4);
        wait(1000, 1, true);
        beams("OBI.", 1, true); // one more, right before the stopper closes
        wait(20, 0, false);
        assertEquals(1, tracker.getCount());
        beams("IBO.", -1, false);
        assertEquals(0, tracker.getCount());
    }

    @Test
    public void ballStillInTheBeamsIsKeptOnce() {
        intake(2);
        wait(1000, 1, true);
        beams("OB", 1, true);
        beams("B", 0, false);
        assertEquals(1, tracker.getCount());
        beams("I.", 1, false);
        assertEquals(1, tracker.getCount());
    }

    @Test
    public void ejectAllAfterWrongPartialGuessNeverGoesNegative() {
        intake(2);
        wait(300, 1, true); // guesses 3 gone, only 2 were there
        wait(20, 0, false);
        assertEquals(0, tracker.getCount());
        beams("IBO.", -1, false); // one was still in
        assertEquals(0, tracker.getCount());
        intake(1);
        assertEquals(1, tracker.getCount());
    }

    @Test
    public void driverCorrectionAndPreload() {
        tracker.setCount(4);
        assertEquals(4, tracker.getCount());
        beams("IBO.", -1, false);
        assertEquals(3, tracker.getCount());
        tracker.setCount(-1);
        assertEquals(0, tracker.getCount());
    }

    @Test
    public void deadInnerBeamIsReported_andClearsWhenItWorksAgain() {
        intake(1);
        assertTrue(tracker.isReliable());
        for (int i = 0; i < 15; i++) {
            beams("O.", 1, false);
        }
        assertFalse(tracker.isReliable());
        beams("OBI.", 1, false);
        assertTrue(tracker.isReliable());
    }
}
