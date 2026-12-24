package org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class RPSPredictionDataCollectorTest {
    @Test
    public void aNumberAlwaysTakesTheSameColumns() {
        assertEquals(" 37.48", RPSPredictionDataCollector.fixed("%6.2f", 37.482918234));
        assertEquals(" +0.30", RPSPredictionDataCollector.fixed("%+6.2f", 0.1 + 0.2));
        assertEquals("    --", RPSPredictionDataCollector.fixed("%6.2f", Double.NaN));
        assertEquals("    --", RPSPredictionDataCollector.fixed("%6.2f", Double.NEGATIVE_INFINITY));
        assertEquals("######", RPSPredictionDataCollector.fixed("%6.2f", -123456.789));
    }

    @Test
    public void controlsFitTheScreenAndKeepTheirRowsInBothModes() {
        String[] lut = RPSPredictionDataCollector.controls(true), manual = RPSPredictionDataCollector.controls(false);
        assertEquals(lut.length, manual.length);
        for (String[] rows : new String[][]{lut, manual}) {
            for (String row : rows) {
                assertTrue(row, row.length() <= RPSPredictionDataCollector.SCREEN_WIDTH);
            }
        }
    }
}
