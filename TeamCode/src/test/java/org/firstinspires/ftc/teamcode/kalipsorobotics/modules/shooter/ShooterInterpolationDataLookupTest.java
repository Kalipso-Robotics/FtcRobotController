package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterInterpolationConfig;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * Pins down ShooterInterpolationDataLookup: safe on an empty or one-row table, exact rows,
 * linear interpolation between rows, clamping to the first/last row outside the table,
 * and no duplicated rows when the lookup is constructed more than once.
 */
public class ShooterInterpolationDataLookupTest {
    private static final double TOL = 1e-9;
    // Taken from the limits, so retuning MIN_HOOD / MAX_HOOD keeps them inside and clampHood does not change them.
    private static final double HOOD_RANGE = ShooterConfig.MAX_HOOD - ShooterConfig.MIN_HOOD;
    private static final double HOOD_A = ShooterConfig.MIN_HOOD + 0.2 * HOOD_RANGE;
    private static final double HOOD_B = ShooterConfig.MIN_HOOD + 0.5 * HOOD_RANGE;
    private static final double HOOD_C = ShooterConfig.MIN_HOOD + 0.9 * HOOD_RANGE;

    private double[] savedData;
    private double savedRpsOffset;
    private double savedHoodOffset;

    @Before
    public void saveConfig() {
        savedData = ShooterInterpolationConfig.shooterData;
        savedRpsOffset = ShooterInterpolationConfig.rpsOffset;
        savedHoodOffset = ShooterInterpolationConfig.hoodOffset;
        ShooterInterpolationConfig.rpsOffset = 0;
        ShooterInterpolationConfig.hoodOffset = 0;
    }

    @After
    public void restoreConfig() {
        ShooterInterpolationConfig.shooterData = savedData;
        ShooterInterpolationConfig.rpsOffset = savedRpsOffset;
        ShooterInterpolationConfig.hoodOffset = savedHoodOffset;
    }

    private static ShooterInterpolationDataLookup lookupFor(double... rows) {
        ShooterInterpolationConfig.shooterData = rows;
        return new ShooterInterpolationDataLookup();
    }

    private static void assertParams(double rps, double hood, IShooterPredictor.ShooterParams p) {
        assertEquals("rps", rps, p.shooterRPS, TOL);
        assertEquals("hood", hood, p.hoodPosition, TOL);
    }

    @Test
    public void emptyTable_returnsSafeDefault() {
        ShooterInterpolationDataLookup lookup = lookupFor();
        assertEquals(0, lookup.getDataPointCount());
        for (double d : new double[]{0, 1500, 10000}) {
            assertParams(ShooterInterpolationConfig.DEFAULT_RPS, ShooterConfig.MIN_HOOD, lookup.predict(d));
        }
    }

    @Test
    public void emptyTable_appliesDriverOffsets() {
        ShooterInterpolationConfig.rpsOffset = 2;
        ShooterInterpolationConfig.hoodOffset = 0.01;
        ShooterInterpolationDataLookup lookup = lookupFor();
        assertParams(ShooterInterpolationConfig.DEFAULT_RPS + 2,
                ShooterConfig.MIN_HOOD + ShooterInterpolationConfig.HOOD_INIT_OFFSET + 0.01, lookup.predict(1500));
    }

    @Test
    public void oneRow_returnsThatRowForAnyDistance() {
        ShooterInterpolationDataLookup lookup = lookupFor(1500, 40, HOOD_A, 450);
        for (double d : new double[]{0, 1500, 10000}) {
            assertParams(40, HOOD_A, lookup.predict(d));
        }
    }

    @Test
    public void exactRows_returnThoseRows() {
        ShooterInterpolationDataLookup lookup = lookupFor(1000, 40, HOOD_A, 400, 2000, 50, HOOD_B, 500, 3000, 60, HOOD_C, 600);
        assertParams(40, HOOD_A, lookup.predict(1000));
        assertParams(50, HOOD_B, lookup.predict(2000));
        assertParams(60, HOOD_C, lookup.predict(3000));
    }

    @Test
    public void twoRows_interpolateLinearly() {
        ShooterInterpolationDataLookup lookup = lookupFor(1000, 40, HOOD_A, 400, 2000, 50, HOOD_B, 500);
        assertParams(42.5, HOOD_A + 0.25 * (HOOD_B - HOOD_A), lookup.predict(1250));
        assertParams(45, (HOOD_A + HOOD_B) / 2, lookup.predict(1500));
    }

    @Test
    public void threeRows_interpolateWithinTheRightSegment() {
        ShooterInterpolationDataLookup lookup = lookupFor(1000, 40, HOOD_A, 400, 2000, 50, HOOD_B, 500, 3000, 60, HOOD_C, 600);
        assertParams(45, (HOOD_A + HOOD_B) / 2, lookup.predict(1500));
        assertParams(57.5, HOOD_B + 0.75 * (HOOD_C - HOOD_B), lookup.predict(2750));
    }

    @Test
    public void aboveMaximum_returnsLastRow() {
        ShooterInterpolationDataLookup lookup = lookupFor(1000, 40, HOOD_A, 400, 2000, 50, HOOD_B, 500, 3000, 60, HOOD_C, 600);
        assertParams(60, HOOD_C, lookup.predict(5000));
    }

    @Test
    public void belowMinimum_returnsFirstRow() {
        ShooterInterpolationDataLookup lookup = lookupFor(1000, 40, HOOD_A, 400, 2000, 50, HOOD_B, 500, 3000, 60, HOOD_C, 600);
        assertParams(40, HOOD_A, lookup.predict(100));
    }

    @Test
    public void rowsOutsideTheHoodLimits_stopAtTheLimits() {
        ShooterInterpolationDataLookup lookup = lookupFor(1000, 40, ShooterConfig.MIN_HOOD - 0.05, 400, 2000, 50, ShooterConfig.MAX_HOOD + 0.05, 500);
        assertParams(40, ShooterConfig.MIN_HOOD, lookup.predict(1000));
        assertParams(50, ShooterConfig.MAX_HOOD, lookup.predict(2000));
    }

    /** The real tuned table: whole rows, sorted by distance, hood inside the LUT range, RPS under the clamp. */
    @Test
    public void realTable_isWellFormed() {
        double[] rows = savedData;
        assertEquals("rows of 4", 0, rows.length % 4);
        for (int i = 0; i < rows.length; i += 4) {
            if (i > 0) org.junit.Assert.assertTrue("sorted at row " + i / 4, rows[i] > rows[i - 4]);
            org.junit.Assert.assertTrue("rps row " + i / 4, rows[i + 1] > 0 && rows[i + 1] <= ShooterInterpolationConfig.MAX_RPS);
            org.junit.Assert.assertTrue("row " + rows[i] + " mm: hood " + rows[i + 2] + " is outside MIN_HOOD.." + "MAX_HOOD, so the robot shoots it at the limit", rows[i + 2] >= ShooterConfig.MIN_HOOD
                    && rows[i + 2] <= ShooterConfig.MAX_HOOD);
            org.junit.Assert.assertTrue("tof row " + i / 4, rows[i + 3] > 0 && rows[i + 3] < 2000);
        }
        ShooterInterpolationDataLookup lookup = lookupFor(rows);
        assertEquals(rows.length / 4, lookup.getDataPointCount());
        assertEquals("tof", rows[3], lookup.timeOfFlightMS(rows[0]), TOL);
        assertParams(rows[1], rows[2], lookup.predict(rows[0])); // exact first row comes back unchanged
    }

    @Test
    public void timeOfFlight_interpolatesAndClamps() {
        ShooterInterpolationDataLookup lookup = lookupFor(1000, 40, HOOD_A, 400, 2000, 50, HOOD_B, 500, 3000, 60, HOOD_C, 700);
        assertEquals(500, lookup.timeOfFlightMS(2000), TOL); // exact row
        assertEquals(450, lookup.timeOfFlightMS(1500), TOL); // midpoint
        assertEquals(650, lookup.timeOfFlightMS(2750), TOL); // right segment
        assertEquals(400, lookup.timeOfFlightMS(100), TOL);  // below: first row
        assertEquals(700, lookup.timeOfFlightMS(9000), TOL); // above: last row
    }

    @Test
    public void timeOfFlight_emptyAndOneRow() {
        assertEquals(ShooterInterpolationConfig.DEFAULT_TOF_MS, lookupFor().timeOfFlightMS(1500), TOL);
        assertEquals(450, lookupFor(1500, 40, HOOD_A, 450).timeOfFlightMS(5000), TOL);
    }

    @Test
    public void constructingTwice_doesNotDuplicateRows() {
        lookupFor(1000, 40, HOOD_A, 400, 2000, 50, HOOD_B, 500);
        ShooterInterpolationDataLookup second = new ShooterInterpolationDataLookup();
        assertEquals(2, second.getDataPointCount());
    }

    @Test
    public void rpsPerMM_isTheSlopeOfTheQuadratic_andZeroOutsideTheTable() {
        // rps = 40 + 5m + 2m^2
        ShooterInterpolationDataLookup lookup = lookupFor(
                1000, 47, HOOD_A, 500, 1500, 52, HOOD_A, 500, 2000, 58, HOOD_A, 500, 3000, 73, HOOD_A, 500);
        assertEquals(0.009, lookup.rpsPerMM(1000), TOL);
        assertEquals(0.015, lookup.rpsPerMM(2500), TOL);
        assertEquals(0, lookup.rpsPerMM(999), 0);
        assertEquals(0, lookup.rpsPerMM(3001), 0);
        assertEquals("two rows: no quadratic", 0, lookupFor(1000, 47, HOOD_A, 500, 2000, 58, HOOD_A, 500).rpsPerMM(1500), 0);
        assertEquals("empty", 0, lookupFor().rpsPerMM(1500), 0);
    }
}
