package org.firstinspires.ftc.teamcode.kalipsorobotics.test.navigation;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;

public class BrakeRunMetricsTest {
    private static final double POS_TOL = 20, SPEED_TOL = 50, DT = 0.01;

    private static List<Position> line(double length) {
        return Arrays.asList(new Position(0, 0, 0), new Position(length, 0, 0));
    }

    @Test
    public void stopsShort_reportsGapAsErrorAndNoOvershootAndNeverSettles() {
        BrakeRunMetrics m = new BrakeRunMetrics(line(1000), POS_TOL, SPEED_TOL);
        for (int i = 0; i <= 100; i++) {
            double x = 920.0 * i / 100;
            m.addSample(i * DT, x, 0, 0, i < 100 ? 1500 : 0);
        }
        BrakeRunMetrics.Result r = m.result();
        assertEquals(80, r.finalPositionErrorMm, 1e-9);
        assertEquals(0, r.overshootMm, 0);
        assertEquals(1500, r.peakSpeedMmPerS, 0);
        assertTrue(Double.isNaN(r.settleTimeS));
        assertEquals(0, r.peakCrossTrackMm, 1e-9);
    }

    @Test
    public void overshootsAndReturns_reportsPeakPastTargetAndSettleTimeOnReturn() {
        BrakeRunMetrics m = new BrakeRunMetrics(line(1000), POS_TOL, SPEED_TOL);
        double[] xs = {0, 500, 1000, 1060, 1040, 1010, 1000};
        double[] speeds = {0, 1500, 1500, 300, 200, 20, 0};
        for (int i = 0; i < xs.length; i++) {
            m.addSample(i * 1.0, xs[i], 0, 0, speeds[i]);
        }
        BrakeRunMetrics.Result r = m.result();
        assertEquals(60, r.overshootMm, 1e-9);
        assertEquals(0, r.finalPositionErrorMm, 1e-9);
        assertEquals(5.0, r.settleTimeS, 1e-9);
    }

    @Test
    public void passingThroughTargetFastDoesNotCountAsSettled() {
        BrakeRunMetrics m = new BrakeRunMetrics(line(1000), POS_TOL, SPEED_TOL);
        m.addSample(0, 1000, 0, 0, 1500);
        m.addSample(1, 1100, 0, 0, 0);
        BrakeRunMetrics.Result r = m.result();
        assertTrue(Double.isNaN(r.settleTimeS));
        assertEquals(100, r.overshootMm, 1e-9);
    }

    @Test
    public void cutsNinetyDegreeCorner_reportsDistanceToNearestLeg() {
        List<Position> l = Arrays.asList(new Position(0, 0, 0), new Position(800, 0, 0), new Position(800, 800, 0));
        BrakeRunMetrics m = new BrakeRunMetrics(l, POS_TOL, SPEED_TOL);
        m.addSample(0, 0, 0, 0, 0);
        m.addSample(1, 700, 0, 0, 1000);
        m.addSample(2, 700, 100, 0, 1000);
        m.addSample(3, 800, 200, 0, 1000);
        m.addSample(4, 800, 800, 0, 0);
        BrakeRunMetrics.Result r = m.result();
        assertEquals(100, r.peakCrossTrackMm, 1e-9);
        assertEquals(0, r.overshootMm, 0);
        assertEquals(0, r.finalPositionErrorMm, 1e-9);
    }

    @Test
    public void finalHeadingError_isWrappedDifferenceFromTargetHeading() {
        List<Position> l = Arrays.asList(new Position(0, 0, 0), new Position(100, 0, Math.toRadians(170)));
        BrakeRunMetrics m = new BrakeRunMetrics(l, POS_TOL, SPEED_TOL);
        m.addSample(0, 100, 0, Math.toRadians(-170), 0);
        assertEquals(20, m.result().finalHeadingErrorDeg, 1e-6);
    }
}
