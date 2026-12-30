package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotSame;
import static org.junit.Assert.assertNull;

public class PositionHistoryTest {

    private static final double TOL = 1e-9;

    @Test
    public void emptyHistory_isNull() {
        assertNull(new PositionHistory(8).at(100));
    }

    @Test
    public void interpolatesMidway() {
        PositionHistory h = new PositionHistory(8);
        h.record(1000, new Position(0, 0, 0));
        h.record(2000, new Position(100, -50, 1.0));
        Position p = h.at(1500);
        assertEquals(50, p.getX(), TOL);
        assertEquals(-25, p.getY(), TOL);
        assertEquals(0.5, p.getTheta(), TOL);
    }

    @Test
    public void headingInterpolatesAcrossTheWrap() {
        PositionHistory h = new PositionHistory(8);
        h.record(1000, new Position(0, 0, Math.toRadians(179)));
        h.record(2000, new Position(0, 0, Math.toRadians(-179)));
        double deg = Math.abs(Math.toDegrees(h.at(1500).getTheta()));
        assertEquals(180, deg, 1e-6);
    }

    @Test
    public void olderThanOldest_isNull_newerThanNewest_isNewest() {
        PositionHistory h = new PositionHistory(8);
        h.record(1000, new Position(1, 2, 0));
        h.record(2000, new Position(3, 4, 0));
        assertNull(h.at(999));
        assertEquals(3, h.at(5000).getX(), TOL);
        assertEquals(1, h.at(1000).getX(), TOL);
    }

    @Test
    public void outOfOrderSampleIsIgnored() {
        PositionHistory h = new PositionHistory(8);
        h.record(2000, new Position(3, 0, 0));
        h.record(1500, new Position(99, 0, 0));
        h.record(2000, new Position(98, 0, 0));
        assertEquals(3, h.at(2000).getX(), TOL);
        assertNull(h.at(1500));
    }

    @Test
    public void capacityWrapAround_keepsNewestWindow() {
        PositionHistory h = new PositionHistory(4);
        for (int i = 1; i <= 10; i++) h.record(i * 100L, new Position(i, 0, 0));
        assertNull(h.at(500));                          // samples 1..6 were overwritten
        assertEquals(7, h.at(700).getX(), TOL);
        assertEquals(8.5, h.at(850).getX(), TOL);
        assertEquals(10, h.at(9999).getX(), TOL);
    }

    @Test
    public void recordCopiesThePosition() {
        PositionHistory h = new PositionHistory(4);
        Position p = new Position(1, 1, 0);
        h.record(100, p);
        p.reset(new Position(50, 50, 0));
        assertEquals(1, h.at(100).getX(), TOL);
        assertNotSame(h.at(100), h.at(100));
    }

    /** Slow loops: samples further apart than the window must not read as standing still. */
    @Test
    public void fitVelocity_samplesFurtherApartThanTheWindow() {
        PositionHistory h = new PositionHistory(8);
        for (int k = 0; k < 4; k++) h.record(1_000_000_000L + k * 150_000_000L, new Position(k * 75, 0, 0)); // 0.5 m/s
        assertEquals(0, h.fit(60_000_000L).vx, TOL);
        assertEquals(0.5, h.fitVelocity(60_000_000L).vx, 1e-6);
        assertEquals(0.5, h.fitVelocity(400_000_000L).vx, 1e-6);
    }

    @Test
    public void fit_recoversVelocityAndAcceleration() {
        PositionHistory h = new PositionHistory(32);
        double v0 = 0.5, a = 0.002; // mm/ms, mm/ms^2
        for (int k = 0; k <= 8; k++) {
            double tMs = k * 8;
            h.record(1_000_000_000L + (long) (tMs * 1e6),
                    new Position(100 + v0 * tMs + 0.5 * a * tMs * tMs, -50 + 2 * v0 * tMs, 0.1 + 0.001 * tMs));
        }
        PositionHistory.Motion m = h.fit(60_000_000L);
        double sMs = 64; // newest time
        assertEquals(v0 + a * sMs, m.vx, 1e-6);
        assertEquals(a, m.ax, 1e-6);
        assertEquals(2 * v0, m.vy, 1e-6);
        assertEquals(0.001, m.omega, 1e-9);
    }
}
