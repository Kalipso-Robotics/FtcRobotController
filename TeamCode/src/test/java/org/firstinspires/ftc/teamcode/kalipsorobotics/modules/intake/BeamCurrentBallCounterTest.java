package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class BeamCurrentBallCounterTest {
    private final BeamCurrentBallCounter counter = new BeamCurrentBallCounter();
    private double timeMs = 0;

    private int run(double ms, int blockCount, int currentBalls) {
        for (double endMs = timeMs + ms; timeMs < endMs; timeMs += 25) {
            counter.update(blockCount, currentBalls, timeMs);
        }
        return counter.getCount();
    }

    @Test
    public void beamsCountAtOnce_andSlowCurrentDoesNotUndoIt() {
        assertEquals(1, run(25, 1, 0));
        assertEquals(1, run(600, 1, 0)); // the current has not caught up yet
        assertEquals(1, run(2000, 1, 1));
    }

    @Test
    public void missedBallIsAddedByTheCurrent_andLaterBeamsCountOnFromThere() {
        run(1000, 1, 1);
        assertEquals(2, run(1000, 1, 2)); // the beams missed the second one
        assertEquals(3, run(1000, 2, 3));
        assertEquals("3 could be 4: keep what the beams say", 4, run(2000, 3, 3));
    }

    @Test
    public void falseBallIsTakenOff_butNotByAShortBlip() {
        run(1000, 2, 2);
        assertEquals(2, run(200, 2, 1));
        assertEquals(2, run(500, 2, 2));
        assertEquals(1, run(1000, 2, 1));
    }

    @Test
    public void withoutUsableCurrentOnlyTheBeamsCount_upToTheCapacity() {
        assertEquals(4, run(3000, 6, -1));
        assertEquals(3, run(25, 5, -1));
        counter.setCount(0, 5);
        assertEquals(0, run(1000, 5, -1));
    }
}
