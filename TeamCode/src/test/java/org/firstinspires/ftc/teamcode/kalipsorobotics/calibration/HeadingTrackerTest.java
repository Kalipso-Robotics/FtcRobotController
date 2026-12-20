package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.junit.Test;

/** Spec 006 T004: unwrapping heading across many turns. */
public class HeadingTrackerTest {

    /** Feeds wrapped headings from start to end (unwrapped) in steps of `step`. */
    private static HeadingTracker spin(double start, double end, double step) {
        HeadingTracker t = new HeadingTracker();
        t.reset(MathFunctions.angleWrapRad(start));
        double dir = Math.signum(end - start);
        for (double a = start + dir * step; dir * (end - a) > 0; a += dir * step) {
            t.add(MathFunctions.angleWrapRad(a));
        }
        t.add(MathFunctions.angleWrapRad(end));
        return t;
    }

    @Test
    public void tenCcwTurns() {
        HeadingTracker t = spin(0, 20 * Math.PI, 0.1);
        assertEquals(20 * Math.PI, t.total(), 1e-9);
        assertEquals(20 * Math.PI, t.maxDeviation(), 1e-9);
        assertEquals(0.1, t.maxStep(), 1e-9);
    }

    @Test
    public void tenCwTurnsIsNegative() {
        HeadingTracker t = spin(0, -20 * Math.PI, 0.1);
        assertEquals(-20 * Math.PI, t.total(), 1e-9);
    }

    @Test
    public void startingNearPiCrossesBoundaryManyTimes() {
        HeadingTracker t = spin(3.1, 3.1 + 14 * Math.PI, 0.13);
        assertEquals(14 * Math.PI, t.total(), 1e-9);
    }

    @Test
    public void maxStepReportsForcedJump() {
        HeadingTracker t = new HeadingTracker();
        t.reset(0);
        t.add(0.1);
        t.add(2.1);
        assertEquals(2.0, t.maxStep(), 1e-12);
    }

    @Test
    public void maxDeviationReportsWobble() {
        HeadingTracker t = new HeadingTracker();
        t.reset(1.0);
        t.add(1.0 + Math.toRadians(3));
        t.add(1.0 - Math.toRadians(1));
        t.add(1.0);
        assertEquals(Math.toRadians(3), t.maxDeviation(), 1e-12);
        assertEquals(0.0, t.total(), 1e-12);
    }

    @Test
    public void resetClearsEverything() {
        HeadingTracker t = spin(0, 6 * Math.PI, 0.2);
        t.reset(0.5);
        assertEquals(0.0, t.total(), 0);
        assertEquals(0.0, t.maxStep(), 0);
        assertEquals(0.0, t.maxDeviation(), 0);
    }
}
