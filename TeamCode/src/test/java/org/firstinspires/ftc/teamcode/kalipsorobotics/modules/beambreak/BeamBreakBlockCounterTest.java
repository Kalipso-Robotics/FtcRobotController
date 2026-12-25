package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

/** Beam timings recorded on the robot, 2026-12-24 (BallCountTest). X. = outer blocked, .X = inner, .. = clear, then ms. */
public class BeamBreakBlockCounterTest {
    private final BeamBreakBlockCounter counter = new BeamBreakBlockCounter();
    private double timeMs = 0;

    /** Reads every 5 ms. */
    private int run(boolean front, double power, String... states) {
        for (String state : states) {
            boolean blocked = state.charAt(0) == 'X' || state.charAt(1) == 'X';
            double endMs = timeMs + Double.parseDouble(state.substring(2));
            while (timeMs < endMs) {
                counter.update(front && blocked, power, !front && blocked, power, timeMs);
                timeMs += 5;
            }
        }
        return counter.getCount();
    }

    @Test
    public void fourRealBallsInTheFront() {
        assertEquals(1, run(true, 1, "..185", "X.7", ".X41", "..1510"));
        assertEquals(2, run(true, 1, "X.6", "XX10", ".X28", "..1075"));
        assertEquals("inner beam only", 3, run(true, 1, ".X6", "..1439"));
        assertEquals("outer beam only", 4, run(true, 1, "X.13", "..583"));
    }

    @Test
    public void fourRealBallsInTheBack() {
        assertEquals("inner beam first", 1, run(false, 1, ".X18", "XX12", ".X9", "..1115"));
        assertEquals("clear inside the ball", 2, run(false, 1, "X.13", "XX24", "..6", ".X10", "..3318"));
        assertEquals("40 ms clear inside the ball", 3, run(false, 1, "X.18", "XX10", "..40", ".X6", "..1031"));
        assertEquals("stopped in the beam", 4, run(false, 1, "X.4523", "..6", "X.96", "..681"));
    }

    @Test
    public void ballStoppedInTheBeam_isTakenOffWhenItReversesOut() {
        assertEquals(1, run(true, 1, "X.500"));
        assertEquals(0, run(true, -1, "X.50", "..500"));
        assertEquals("never below 0", 0, run(true, -1, "X.20", "..500"));
        assertEquals("but the total keeps every ball out", -1, counter.getTotal());
    }
}
