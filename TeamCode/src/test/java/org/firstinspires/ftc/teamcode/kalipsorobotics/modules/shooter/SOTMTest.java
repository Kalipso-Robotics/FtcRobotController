package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterInterpolationConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.PoseHistory;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class SOTMTest {
    private static final double GX = 3000, GY = 0;
    private ShooterInterpolationDataLookup savedLut;

    /** LUT whose tof column is exactly 344 + 0.186*d over 0..5000 mm (linear, so interpolation adds no error). */
    static ShooterInterpolationDataLookup linearTofLut() {
        double[] saved = ShooterInterpolationConfig.shooterData;
        double[] rows = new double[11 * 5];
        for (int r = 0; r <= 10; r++) {
            double d = 500 * r;
            System.arraycopy(new double[]{d, 40, 0.5, 10, 344 + 0.186 * d}, 0, rows, r * 5, 5);
        }
        ShooterInterpolationConfig.shooterData = rows;
        try {
            return new ShooterInterpolationDataLookup();
        } finally {
            ShooterInterpolationConfig.shooterData = saved;
        }
    }

    @Before
    public void config() {
        savedLut = SOTM.lut;
        SOTM.lut = linearTofLut();
        SOTMConfig.K = 1;
        SOTMConfig.RELEASE_LATENCY_MS = 0;
        SOTMConfig.MAX_ITERATIONS = 6;
        SOTMConfig.CONVERGE_TOL_MM = 1;
    }

    @After
    public void restore() {
        SOTM.lut = savedLut;
        SOTMConfig.K = 1;
    }

    private static PoseHistory.Motion motion(double x, double y, double th, double vx, double vy, double w) {
        return new PoseHistory.Motion(1000, x, y, th, vx, vy, w, 0, 0, 0);
    }

    private static SOTM.Solution solve(PoseHistory.Motion m) {
        return SOTM.solve(GX, GY, 0, m, m.sampleNanos, 0, 0);
    }

    @Test
    public void stationary_equalsStaticAim() {
        SOTM.Solution s = solve(motion(0, 1000, 0.3, 0, 0, 0));
        assertEquals(Math.atan2(GY - 1000, GX), s.aimHeadingRad, 1e-12);
        assertEquals(Math.hypot(GX, 1000), s.shotDistanceMM, 1e-9);
        assertTrue(s.converged);
    }

    @Test
    public void jitterBelowDeadband_isZeroed() {
        SOTM.Solution s = solve(motion(0, 0, 0, 0.01, 0.01, 0.0001));
        assertEquals(0, s.aimHeadingRad, 1e-12);
    }

    @Test
    public void strafing_leadsOppositeToVelocity() {
        double v = 1.0; // mm/ms, +y
        SOTM.Solution s = solve(motion(0, 0, 0, 0, v, 0));
        // Ball inherits +y velocity, so aim must point to -y of the goal.
        assertTrue(s.aimHeadingRad < 0);
        // Converged lead: tan(aim) = -v*t/dist along x
        assertEquals(-v * s.flightTimeMS, Math.tan(s.aimHeadingRad) * GX, 2.0);
        assertTrue(s.converged);
    }

    @Test
    public void drivingTowardGoal_shortensShot() {
        double v = 1.0;
        SOTM.Solution s = solve(motion(0, 0, 0, v, 0, 0));
        assertEquals(GX - v * s.flightTimeMS, s.shotDistanceMM, 2.0);
    }

    @Test
    public void spinWithOffset_addsOmegaCrossR() {
        // r = (100, 0) at heading 0
        double w = 0.002; // rad/ms -> v_L = w * (0, 100) = (0, 0.2) mm/ms in +y
        PoseHistory.Motion spinning = motion(0, 0, 0, 0, 0, w), still = motion(0, 0, 0, 0, 0, 0);
        SOTM.Solution spin = SOTM.solve(GX, GY, 0, spinning, spinning.sampleNanos, 100, 0);
        // Same translation without spin must aim differently from the spinning case.
        SOTM.Solution stillSolution = SOTM.solve(GX, GY, 0, still, still.sampleNanos, 100, 0);
        assertTrue(spin.aimHeadingRad < stillSolution.aimHeadingRad);
    }

    /** The table SOTM really uses (built from ShooterInterpolationConfig) returns each row's tof column exactly. */
    @Test
    public void realLut_readsTheTofColumn() {
        double[] rows = ShooterInterpolationConfig.shooterData;
        assertTrue("has rows", rows.length >= 5);
        for (int i = 0; i + 4 < rows.length; i += 5) {
            assertEquals("tof at " + rows[i] + " mm", rows[i + 4], savedLut.timeOfFlightMS(rows[i]), 1e-9);
        }
    }

    @Test
    public void kZero_equalsStaticAim() {
        SOTMConfig.K = 0;
        SOTM.Solution s = solve(motion(0, 0, 0, 0, 1.0, 0));
        assertEquals(0, s.aimHeadingRad, 1e-12);
        assertEquals(GX, s.shotDistanceMM, 1e-9);
        assertEquals(0, s.flightTimeMS, 1e-12);
    }

    @Test
    public void kTwo_doublesTheLeadTime() {
        SOTMConfig.K = 2;
        double v = 1.0;
        SOTM.Solution s = solve(motion(0, 0, 0, 0, v, 0));
        // Lead time = K * LUT tof at the solved distance; the aim offset still follows it.
        assertEquals(2 * SOTM.lut.timeOfFlightMS(s.shotDistanceMM), s.flightTimeMS, 2.0);
        assertEquals(-v * s.flightTimeMS, Math.tan(s.aimHeadingRad) * GX, 2.0);
        SOTMConfig.K = 1;
        SOTM.Solution k1 = solve(motion(0, 0, 0, 0, v, 0));
        // Lateral lead at least doubles (a bit more: the longer virtual shot has a longer tof). Both negative.
        assertTrue("K=2 lead vs K=1", Math.tan(s.aimHeadingRad) < 2 * Math.tan(k1.aimHeadingRad));
        assertTrue(s.converged);
    }

    @Test
    public void unconvergedWhenIterationsExhausted() {
        SOTMConfig.MAX_ITERATIONS = 1;
        SOTMConfig.CONVERGE_TOL_MM = 1e-9;
        assertTrue(!solve(motion(0, 0, 0, 1, 1, 0)).converged);
    }
}
