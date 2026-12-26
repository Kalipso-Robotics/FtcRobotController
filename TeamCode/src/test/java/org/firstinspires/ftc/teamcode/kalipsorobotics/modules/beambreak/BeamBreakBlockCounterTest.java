package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;
import org.junit.Test;

/** Beam timings recorded on the robot, 2026-12-24 (BallCountTest). X. = outer blocked, .X = inner, .. = clear, then ms. */
public class BeamBreakBlockCounterTest {
    private final BeamBreakBlockCounter counter = new BeamBreakBlockCounter();
    private double timeMs = 0;
    private double volts = BallCountConfig.SPEED_VOLTAGE;

    /** Reads every 5 ms. */
    private int run(boolean front, double power, String... states) {
        for (String state : states) {
            boolean outer = state.charAt(0) == 'X';
            boolean inner = state.charAt(1) == 'X';
            double endMs = timeMs + Double.parseDouble(state.substring(2));
            while (timeMs < endMs) {
                counter.update(front && outer, front && inner, power, !front && outer, !front && inner, power, timeMs);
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
        assertEquals(1, run(true, 1, "X.100"));
        assertEquals(0, run(true, -1, "X.50", "..500"));
        assertEquals("never below 0", 0, run(true, -1, "X.20", "..500"));
        assertEquals("but the total keeps every ball out", -1, counter.getFrontTotal());
    }

    @Test
    public void ballRollingBackIntoTheBeamAfterTheStop_isNotANewOne() {
        assertEquals(1, run(true, 1, "X.14", "..9", ".X52", "..1893")); // 2026-12-25, step 3
        assertEquals(1, run(true, 0, ".X9", "..22", ".X21", "..45", ".X200"));
        assertEquals("still not when the intake starts again", 1, run(true, 1, ".X87", "..500"));
    }

    @Test
    public void ballParkedInTheOuterBeam_meansFull() {
        assertEquals(1, run(false, 1, "X.18", "XX16", ".X15", "..500"));
        assertEquals(4, run(false, 1, "X.56", "..51", "X.48", "..20", "X.25", "..22", "X.53", "..60", "X.47", "..14", "X.103", "..26", "X.267"));
        assertEquals("never above the capacity", 4, run(false, 1, "..500", "X.20", "..500"));
    }

    @Test
    public void reversingWithClearBeams_meansEmpty_butAShortReverseDoesNot() {
        counter.setCount(4);
        assertEquals(3, run(true, -1, ".X21", "..400"));
        assertEquals(3, run(true, 0, "..1000"));
        assertEquals(0, run(true, -1, "..900"));
    }

    @Test
    public void ballParkedInTheInnerBeam_meansThree() {
        assertEquals(2, run(true, 1, "X.7", ".X41", "..500", "X.6", ".X28", "..500")); // the beams missed the third
        assertEquals("rolls back after the stop", 3, run(true, 0, "..100", ".X500"));
    }

    @Test
    public void stoppingWithABallHalfway_doesNotMeanThree() {
        assertEquals(1, run(false, 1, "X.7", ".X20"));
        assertEquals(1, run(false, 0, ".X2000"));
    }

    /** Intake running with clear beams at these speeds. */
    private int speed(double ms, double frontRPS, double backRPS) {
        for (double endMs = timeMs + ms; timeMs < endMs; timeMs += 5) {
            counter.update(false, false, 1, false, false, 1, timeMs);
            if (timeMs % 25 == 0) {
                counter.updateMotors(frontRPS, backRPS, true, volts, timeMs);
            }
        }
        return counter.getCount();
    }

    /** Speeds and voltages measured on 2026-12-25. */
    @Test
    public void motorSpeedFindsABallNoBeamSaw() {
        counter.setEmptySpeed(24.7, 25.4);
        assertEquals(1, run(true, 1, "X.10", ".X25", "..500"));
        volts = 11.3;
        assertEquals("missed by the beams", 2, speed(1500, 10.3, 19.2));
        assertEquals(3, run(true, 1, "X.10", ".X25", "..500"));
        volts = 11.0;
        assertEquals("never 4 by itself", 3, speed(5000, 6.1, 17.3));
        assertEquals("the beams tell 4 from 3", 4, run(true, 1, "X.13", "..500"));
        assertEquals("and the speed keeps it", 4, speed(2000, 6.1, 17.3));
    }

    @Test
    public void motorSpeedFindsTwoBallsInTheBackNoBeamSaw() {
        counter.setEmptySpeed(24.7, 25.4);
        assertEquals(1, run(false, 1, "X.10", ".X25", "..500"));
        volts = 10.3;
        assertEquals(3, speed(1500, 0, 8.0));
    }

    /** 2026-12-25, step 8: the third ball blocked the back beams for 118 ms, which looks like two that touch. */
    @Test
    public void motorSpeedTellsOneSlowBallFromTwo() {
        counter.setEmptySpeed(24.7, 25.4);
        assertEquals("the beams alone", 2, run(false, 1, "XX130", "..500"));
        volts = 11.9;
        assertEquals(1, speed(1500, 22.1, 22.8));
    }

    /** 2026-12-25, 15:21: the robot said 0 and 3 here, because every sample of a slightly wrong table counted again. */
    @Test
    public void aLongHoldDoesNotOutvoteTheBeams() {
        counter.setEmptySpeed(24.7, 25.4);
        volts = 11.9;
        assertEquals(1, run(true, 1, "X.10", ".X25", "..500"));
        assertEquals(1, speed(10_000, 22.2, 23.1));
        volts = 11.3;
        assertEquals(2, run(true, 1, ".X28", "..500"));
        assertEquals(2, speed(10_000, 10.3, 19.2));
    }

    /** Two balls on one day turned like three on another. */
    @Test
    public void whereTheSpeedFitsTwoCounts_theBeamsDecide() {
        counter.setEmptySpeed(24.7, 25.4);
        for (int balls = 2; balls <= 3; balls++) {
            counter.setCount(balls);
            assertEquals(balls, speed(3000, 24.7 - 11.8, 25.4 - 4.5));
        }
    }

    @Test
    public void aKnownCountForgetsTheOldSpeed() {
        counter.setEmptySpeed(24.7, 25.4);
        counter.setCount(3);
        assertEquals(3, speed(2000, 0, 12.9));
        counter.setCount(0);
        assertEquals(0, counter.getCount());
        assertEquals(1, run(true, 1, "X.10", ".X25", "..100"));
    }

    @Test
    public void aSlowlyChangingEmptySpeedIsNotABall() {
        counter.setEmptySpeed(23.3, 23.7);
        for (double lost = 0; lost < 4; lost += 0.25) {
            assertEquals(0, speed(1500, 23.3 - lost, 23.7 - lost));
        }
        assertEquals(1, speed(1500, 16.3, 15.7));
    }

    @Test
    public void aDifferentBatteryChangesNoCount() {
        counter.setEmptySpeed(23.3, 23.7);
        for (double newVolts : new double[]{13.8, 10.5, 12.5}) { // jumps, so nothing can be learned in between
            volts = newVolts;
            double front = 23.3 * volts / 12.5; // empty speed goes with the voltage, the drop per ball does not
            double back = 23.7 * volts / 12.5;
            counter.setCount(3);
            assertEquals(volts + " V", 0, speed(4000, front, back));
            counter.setCount(1);
            assertEquals(volts + " V", 1, speed(2500, front - 2, back - 2));
            assertEquals(volts + " V", 2, speed(2500, front - 12, back - 4));
            assertEquals(volts + " V", 3, speed(2500, 0, back - 12.5));
        }
    }

    @Test
    public void onAWeakBatteryOneBallTakesLongerToPass() {
        volts = 10.5;
        speed(100, 0, 0);
        assertEquals(1, run(true, 1, "X.6", "XX88", ".X15", "..500"));
    }

    @Test
    public void aBlockTooLongForOneBall_isTwoThatTouch() {
        assertEquals(1, run(true, 1, "X.6", "XX58", ".X20", "..500"));
        assertEquals(3, run(true, 1, "X.6", "XX58", ".X43", "..500"));
    }
}
