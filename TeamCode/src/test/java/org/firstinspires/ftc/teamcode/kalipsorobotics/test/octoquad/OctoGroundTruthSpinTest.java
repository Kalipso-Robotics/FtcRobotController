package org.firstinspires.ftc.teamcode.kalipsorobotics.test.octoquad;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.junit.Test;

public class OctoGroundTruthSpinTest {

    private static final double THETA = 10 * 2 * Math.PI; // 10 CCW turns

    /** Simulate pods at known positions (board frame, about the pivot) and spin them. */
    private static double[] spin(double yX, double yX2, double xY, double theta) {
        return OctoGroundTruthSpin.solveSpin(-yX * theta, -yX2 * theta, xY * theta, theta);
    }

    @Test
    public void recoversCadGeometrySpunAboutCentre() {
        // CAD: X pod 76.0 mm right, X2 76.0 left, Y pod 36.1 mm in front. Quickstart:
        // offset = centre - mathematical TCP = (-36.1, +76.0).
        double[] g = spin(-76.0, 76.0, 36.1, THETA);
        assertEquals(-36.1, g[0], 1e-9);
        assertEquals(76.0, g[1], 1e-9);
        assertEquals(152.0, g[2], 1e-9);
        assertEquals(0.0, g[3], 1e-9);
    }

    @Test
    public void trackWidthIgnoresPivotAndClockwiseAgrees() {
        // Pivot 10 mm right of centre: pods sit 10 mm further left of it. CW spin.
        double[] g = spin(-66.0, 86.0, 36.1, -THETA);
        assertEquals(152.0, g[2], 1e-9);
        assertEquals(10.0, g[3], 1e-9);
        assertEquals(-36.1, g[0], 1e-9);
    }

    @Test
    public void matchesOldOctoTuneOnRealSpin() {
        // 2026-12-05 15:43 CCW spin: rawY 53282 at cpmY 19.95899; OctoTune reported yPodBehind -42.49.
        double[] g = OctoGroundTruthSpin.solveSpin(0, 0, 53282 / 19.95899, THETA);
        assertEquals(-42.49, g[0], 0.01);
    }

    /**
     * Last HEADING row before each '# RESULT heading' line (CSV order rawX,rawY,rawX2), with the
     * counts/mm OctoTune had in effect, must reproduce OctoTune's yPodBehind / xPodRight /
     * trackWidth to the printed 0.01 mm. Sign of theta from netDeg (board frame).
     */
    private static void replay(int rawX, int rawY, int rawX2, double cx, double cx2, double cy, double netDeg,
                               double tcpX, double tcpYSpin, double track) {
        double theta = Math.signum(netDeg) * THETA;
        double[] g = OctoGroundTruthSpin.solveSpin(rawX / cx, rawX2 / cx2, rawY / cy, theta);
        assertEquals(tcpX, g[0], 0.006);
        assertEquals(tcpYSpin, g[1], 0.006);
        assertEquals(track, g[2], 0.006);
    }

    @Test
    public void replaysAllRealSpinsToOctoTuneResults() {
        // 12-05 15:43 CCW
        replay(99827, 53282, -93092, 19.96883, 19.97129, 19.95899, 3599.7, -42.49, 79.56, 153.75);
        // 12-05 15:38 CW
        replay(-103683, -49603, 88569, 19.96883, 19.97129, 19.95899, -3598.6, -39.55, 82.64, 153.22);
        // 12-05 15:41 CW
        replay(-91697, -35557, 100415, 19.96883, 19.97129, 19.95899, -3601.9, -28.35, 73.08, 153.11);
        // 12-05 15:05 CW (the 'wrong side on the wall' run), Y cpm measured that session
        replay(-95348, -85150, 97213, 19.96883, 19.97129, 19.95899, -3600.8, -67.90, 75.99, 153.46);
        // 11-22 21:40 CW, cpm measured that session
        replay(-103640, -55069, 88621, 20.08448, 20.05249, 19.96309, -3601.5, -43.90, 82.13, 152.46);
    }

    @Test
    public void scalarIsTrueOverReported() {
        assertEquals(1.02, OctoGroundTruthSpin.headingScalar(10, Math.toRadians(3600 / 1.02)), 1e-9);
        assertEquals(1.02, OctoGroundTruthSpin.headingScalar(10, -Math.toRadians(3600 / 1.02)), 1e-9);
    }

    @Test
    public void scalarAtBoardOneMatchesOldSeededRuns() {
        // Old runs had the board at seed s, so the board-1.0 reading would have been netDeg / s.
        // 15:43: seed 1.0202, netDeg 3599.7 -> OctoTune 1.0203.
        assertEquals(1.0203, OctoGroundTruthSpin.headingScalar(10, Math.toRadians(3599.7 / 1.0202)), 1e-4);
        // 11-22 21:40: seed 1.0206 (back-solved 1.0202 * 3601.5 / 3600), netDeg -3601.5 -> 1.0202.
        assertEquals(1.0202, OctoGroundTruthSpin.headingScalar(10, Math.toRadians(-3601.5 / 1.0206)), 1e-4);
    }

    /** Same unwrap expression read() uses, over 10 turns at 5 deg/step, for either firmware wrap range. */
    private static double unwrap(double dirSign, boolean zeroTo2Pi) {
        double unwrapped = 0, last = 0;
        double maxStep = 0;
        for (int i = 1; i <= 720; i++) {
            double truth = dirSign * Math.toRadians(5.0 * i);
            double h = zeroTo2Pi ? ((truth % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI)
                    : MathFunctions.angleWrapRad(truth);
            double step = MathFunctions.angleWrapRad(h - last);
            maxStep = Math.max(maxStep, Math.abs(step));
            unwrapped += step;
            last = h;
        }
        assertTrue(maxStep < Math.PI / 2);
        return unwrapped;
    }

    @Test
    public void unwrapCountsTenTurnsEitherWayAndEitherWrapRange() {
        assertEquals(20 * Math.PI, unwrap(1, false), 1e-9);
        assertEquals(-20 * Math.PI, unwrap(-1, false), 1e-9);
        assertEquals(20 * Math.PI, unwrap(1, true), 1e-9);
        assertEquals(-20 * Math.PI, unwrap(-1, true), 1e-9);
    }

    @Test
    public void wrongHandednessGivesNegativeTrack() {
        // If the IMU heading sign disagreed with the pods (bad INVERT_* or MIRROR), theta flips
        // and solveSpin returns a negative track and TCP_Y. blockReason's track gate catches it.
        double[] g = OctoGroundTruthSpin.solveSpin(76.0 * THETA, -76.0 * THETA, 36.1 * THETA, -THETA);
        assertEquals(-152.0, g[2], 1e-9);
        assertEquals(-76.0, g[1], 1e-9);
    }
}
