package org.firstinspires.ftc.teamcode.kalipsorobotics.test.turret;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.junit.Test;

public class TurretServoLogTest {
    /** The "fighting" number: 0 at matching ends, the whole travel at opposite ends. */
    @Test
    public void gapDeg_isHowFarApartTheServosAre() {
        double min1 = 600 + 0.82 * 1800, max1 = 600 + 0.07 * 1800, min2 = 600 + 0.77 * 1800, max2 = 600 + 0.03 * 1800;
        assertEquals(0, TurretServoLog.gapDeg(min1, min2), 1e-6);
        assertEquals(0, TurretServoLog.gapDeg(max1, max2), 1e-6);
        assertEquals(TurretConfig.TUNER_TRAVEL_DEG, TurretServoLog.gapDeg(max1, min2), 1e-6);
    }
}
