package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Each step is one reading of a side's two beams: '.' clear, 'O' outer only, 'B' both, 'I' inner only. */
public class BeamBreakPairCounterTest {

    private final BeamBreakPairCounter counter = new BeamBreakPairCounter();
    private double timeMs = 0;
    private double readEveryMs = 10; // slower than CLEAR_FLICKER_MS, so one clear read is a real gap

    private int front(String steps, double direction) {
        for (char c : steps.toCharArray()) {
            counter.update(c == 'O' || c == 'B', c == 'I' || c == 'B', direction, false, false, 0, timeMs += readEveryMs);
        }
        return counter.getCount();
    }

    private int back(String steps, double direction) {
        for (char c : steps.toCharArray()) {
            counter.update(false, false, 0, c == 'O' || c == 'B', c == 'I' || c == 'B', direction, timeMs += readEveryMs);
        }
        return counter.getCount();
    }

    @Test
    public void intakeAddsAndRegurgitateSubtracts() {
        assertEquals(1, front("OBI.", 1));
        assertEquals(3, front("OBI.OBI.", 1));
        assertEquals(2, front("IBO.", -1));
        assertEquals(0, front("IBO.IBO.", -1));
    }

    @Test
    public void countsAsSoonAsItIsInBothBeams() {
        assertEquals(0, front("O", 1));
        assertEquals(1, front("B", 1));
        assertEquals(0, front("O", -1)); // changed its mind
    }

    @Test
    public void flickerThroughAHoleCancels() {
        assertEquals(1, front("O.OBOBIBI.", 1));
    }

    @Test
    public void missedStepGoesTheWayTheIntakeTurns() {
        assertEquals(1, front("B.", 1));
        assertEquals(0, front("B.", -1));
    }

    @Test
    public void bothSidesAddUp_andPassingThroughNets() {
        front("OBI.OBI.", 1);
        assertEquals(3, back("OBI.", 1));
        assertEquals(2, back("IBO.", 0)); // pushed out of the far side
        assertEquals(1, back("IBO.", 0)); // back is now -1 on its own, the total is still right
    }

    @Test
    public void neverNegative_andRecovers() {
        assertEquals(0, front("IBO.", -1));
        assertEquals(1, front("OBI.", 1));
    }

    @Test
    public void resetAfterShot_keepsTheBallInTheBeams() {
        front("OBI.OBI.OB", 1);
        assertEquals(3, counter.getCount());
        counter.reset();
        assertEquals(1, counter.getCount());
        assertEquals(1, front("I.", 1));
        counter.reset();
        assertEquals(0, counter.getCount());
    }

    @Test
    public void preloadAndSnapshot() {
        counter.setCount(4);
        BeamBreakData data = counter.snapshot(true, 123);
        assertEquals(4, data.getCount());
        assertTrue(data.isFull());
        assertEquals(5, front("OB", 1));
        data = counter.snapshot(true, 124);
        assertTrue(data.isBlocked(0) && data.isBlocked(1) && !data.isBlocked(2) && !data.isBlocked(3));
    }

    @Test
    public void bothBeamsFlickeringClearIsNotAnotherBall() {
        readEveryMs = 4;
        assertEquals(1, front("OB.BBI.", 1));
        assertEquals(1, front("....", 1));
    }

    @Test
    public void aRealGapBetweenTouchingBallsStillCounts() {
        readEveryMs = 4;
        assertEquals(2, front("OBI...OBI...", 1));
        assertEquals(4, front("OBI.OBI", 1)); // even a gap seen by one read only
    }

    @Test
    public void resetDuringAFlickerKeepsTheBallsInTheBeams() {
        readEveryMs = 4;
        front("OBI...OB", 1);
        front(".", 1);
        counter.reset();
        assertEquals(1, front("BI...", 1));
    }

    @Test
    public void longBlindGapFollowsTheMotor() {
        front("O", 1);
        timeMs += 40;
        assertEquals(1, front(".", 1)); // went right through while nobody looked
    }
}
