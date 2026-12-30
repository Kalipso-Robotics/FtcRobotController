package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterInterpolationConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class SOTMTest {
    private static final double GX = 3000, GY = 0;
    private ShooterInterpolationDataLookup savedLut;

    /** LUT whose tof column is exactly 344 + 0.186*d over 0..5000 mm (linear, so interpolation adds no error). */
    static ShooterInterpolationDataLookup linearTofLut() {
        double[] saved = ShooterInterpolationConfig.shooterData;
        double[] rows = new double[11 * 4];
        for (int r = 0; r <= 10; r++) {
            double d = 500 * r;
            System.arraycopy(new double[]{d, 40, 0.5, 344 + 0.186 * d}, 0, rows, r * 4, 4);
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
        SOTMConfig.K_FLYWHEEL = 1;
        SOTMConfig.MAX_ITERATIONS = 6;
    }

    @After
    public void restore() {
        SOTM.lut = savedLut;
        SOTMConfig.ENABLED = true;
        SOTMConfig.K = 1;
    }

    private static PositionHistory.Motion motion(double x, double y, double th, double vx, double vy, double w) {
        return new PositionHistory.Motion(1000, x, y, th, vx, vy, w, 0, 0, 0);
    }

    private static SOTM.Solution solve(PositionHistory.Motion m) {
        return SOTM.solve(GX, GY, 0, m, 0, 0);
    }

    @Test
    public void stationary_equalsStaticAim() {
        SOTM.Solution s = solve(motion(0, 1000, 0.3, 0, 0, 0));
        assertEquals(Math.atan2(GY - 1000, GX), s.aimHeadingRad, 1e-12);
        assertEquals(Math.hypot(GX, 1000), s.shotDistanceMM, 1e-9);
    }

    @Test
    public void tof_isTheFixedPointOfTheLoop() {
        // K = 1: tof = f(|G - (P + v*tof)|) = f(|G' - P|) = f(shot distance)
        SOTM.Solution s = solve(motion(0, 0, 0, 0.7, 0.9, 0));
        assertEquals(SOTM.lut.timeOfFlightMS(s.shotDistanceMM), s.flightTimeMS, 1.0);
    }

    @Test
    public void strafing_leadsOppositeToVelocity() {
        double v = 1.0; // mm/ms, +y
        SOTM.Solution s = solve(motion(0, 0, 0, 0, v, 0));
        // Ball inherits +y velocity, so aim must point to -y of the goal.
        assertTrue(s.aimHeadingRad < 0);
        // Converged lead: tan(aim) = -v*t/dist along x
        assertEquals(-v * s.flightTimeMS, Math.tan(s.aimHeadingRad) * GX, 2.0);
    }

    @Test
    public void drivingTowardGoal_shortensShot() {
        double v = 1.0;
        SOTM.Solution s = solve(motion(0, 0, 0, v, 0, 0));
        assertEquals(GX - v * s.flightTimeMS, s.shotDistanceMM, 2.0);
    }

    /** The table SOTM really uses (built from ShooterInterpolationConfig) returns each row's tof column exactly. */
    @Test
    public void realLut_readsTheTofColumn() {
        double[] rows = ShooterInterpolationConfig.shooterData;
        assertTrue("has rows", rows.length >= 4);
        for (int i = 0; i + 3 < rows.length; i += 4) {
            assertEquals("tof at " + rows[i] + " mm", rows[i + 3], savedLut.timeOfFlightMS(rows[i]), 1e-9);
        }
    }

    /** K = 0 is the off switch: even a fresh solution is not used, so turret, RPS and LB all act as without SOTM. */
    @Test
    public void enabledFalseOrKZero_turnsSotmOff() {
        SharedData.setSOTMSolution(new SOTM.Solution(0, 0, 0, 1500, 600, System.nanoTime()));
        try {
            assertTrue(SOTM.isActive());
            SOTMConfig.ENABLED = false;
            assertFalse(SOTM.isActive());
            SOTMConfig.ENABLED = true;
            assertTrue(SOTM.isActive());
            SOTMConfig.K = 0;
            assertFalse(SOTM.isActive());
        } finally {
            SharedData.setSOTMSolution(null);
        }
    }

    @Test
    public void kZero_equalsStaticAim() {
        SOTMConfig.K = SOTMConfig.K_FLYWHEEL = 0;
        SOTM.Solution s = solve(motion(0, 0, 0, 0, 1.0, 0));
        assertEquals(0, s.aimHeadingRad, 1e-12);
        assertEquals(GX, s.shotDistanceMM, 1e-9);
        assertEquals(0, s.flightTimeMS, 1e-12);
    }

    /** Driving diagonally: K moves only the aim, K_FLYWHEEL only the distance the RPS and hood use. */
    @Test
    public void turretAndFlywheelLeadsAreSeparate() {
        PositionHistory.Motion m = motion(0, 0, 0, 0.7, 0.9, 0);
        SOTM.Solution both = solve(m);
        SOTMConfig.K = 1.5;
        SOTM.Solution turret = solve(m);
        assertTrue("aims further back", turret.aimHeadingRad < both.aimHeadingRad - 0.01);
        assertEquals(both.shotDistanceMM, turret.shotDistanceMM, 1e-9);
        SOTMConfig.K = 1;
        SOTMConfig.K_FLYWHEEL = 0;
        SOTM.Solution flywheel = solve(m);
        assertEquals(both.aimHeadingRad, flywheel.aimHeadingRad, 1e-12);
        assertEquals("the real distance", GX, flywheel.shotDistanceMM, 1e-9);
    }

    @Test
    public void kTwo_doublesTheLeadTime() {
        SOTMConfig.K = 2;
        double v = 1.0;
        SOTM.Solution s = solve(motion(0, 0, 0, 0, v, 0));
        assertEquals(-v * s.flightTimeMS, Math.tan(s.aimHeadingRad) * GX, 2.0);
        SOTMConfig.K = 1;
        SOTM.Solution k1 = solve(motion(0, 0, 0, 0, v, 0));
        // t' = K * t: the iterated tof does not depend on K, so the lead time exactly doubles.
        assertEquals(2 * k1.flightTimeMS, s.flightTimeMS, 1e-9);
    }

    /** The robot velocity is only worked out when something asks for it, once per odometry read. */
    @Test
    public void off_neverWorksOutTheVelocity() {
        int[] reads = {0};
        SOTM sotm = new SOTM(null);
        SharedData.setShotMotion(() -> {
            reads[0]++;
            return motion(0, 0, 0, 0, 1, 0);
        });
        try {
            SOTMConfig.K = 0;
            sotm.update();
            assertEquals(0, reads[0]);
            SOTMConfig.K = 1;
            sotm.update();
            sotm.update();
            assertEquals(1, reads[0]);
        } finally {
            SharedData.setShotMotion(null);
            SharedData.setSOTMSolution(null);
        }
    }
}
