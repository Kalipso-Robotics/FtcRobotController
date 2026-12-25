package org.firstinspires.ftc.teamcode.kalipsorobotics.test.turret;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.junit.Test;

public class TurretServoLogTest {
    /** The "fighting" number: 0 with both at their zeros, and one tooth of the 60T servo gear (6 deg of servo) is ~8.9 deg of turret. */
    @Test
    public void gapDeg_isHowFarApartTheServosAre() {
        double zero1 = 600 + 0.9 * 1800, zero2 = 600 + 0.9 * 1800, toothUs = 6 / TurretConfig.SERVO_RANGE_DEG * 2000;
        assertEquals(0, TurretServoLog.gapDeg(zero1, zero2), 1e-6);
        assertEquals(0, TurretServoLog.gapDeg(zero1 - 500, zero2 - 500), 1e-6);
        assertEquals(6 * 1.4881, TurretServoLog.gapDeg(zero1, zero2 + toothUs), 1e-3);
    }
}
