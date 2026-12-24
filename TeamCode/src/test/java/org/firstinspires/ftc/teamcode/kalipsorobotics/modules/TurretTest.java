package org.firstinspires.ftc.teamcode.kalipsorobotics.modules;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.junit.Test;

public class TurretTest {

    @Test
    public void gearRatio_matchesCad() {
        assertEquals(1.2065, TurretConfig.TURRET_DEG_PER_SERVO_DEG, 1e-4);
    }

    @Test
    public void straightAhead_isZeroPosition() {
        assertEquals(TurretConfig.SERVO_ZERO_POS, Turret.servoPosFromTurretDeg(0), 1e-12);
        assertEquals(0, Turret.turretDegFromServoPos(TurretConfig.SERVO_ZERO_POS), 1e-12);
    }

    @Test
    public void degToPosToDeg_roundTripsAcrossReachableRange() {
        for (double deg = TurretConfig.MIN_TURRET_DEG; deg <= TurretConfig.MAX_TURRET_DEG; deg += 7.5) {
            assertEquals(deg, Turret.turretDegFromServoPos(Turret.servoPosFromTurretDeg(deg)), 1e-9);
        }
    }

    @Test
    public void targetBeyondRange_clampsToLimit() {
        assertEquals(TurretConfig.MAX_TURRET_DEG, Turret.clampTurretDeg(TurretConfig.MAX_TURRET_DEG + 15), 1e-12);
        assertEquals(TurretConfig.MIN_TURRET_DEG, Turret.clampTurretDeg(TurretConfig.MIN_TURRET_DEG - 15), 1e-12);
        assertEquals(12.4, Turret.clampTurretDeg(12.4), 1e-12);
    }

    @Test
    public void servoPos_staysInsideZeroToOne() {
        for (double deg = -360; deg <= 360; deg += 5) {
            double pos = Turret.servoPosFromTurretDeg(Turret.clampTurretDeg(deg));
            assertTrue("deg=" + deg + " pos=" + pos, pos >= 0 && pos <= 1);
        }
    }

    @Test
    public void bothServos_hitTheirMeasuredEndsTogether() {
        // Measured forward at 600-2400 us: turret1 0.82 to 0.07, turret2 0.77 to 0.03. Turret uses 500-2500 us.
        assertEquals(0.05 + 0.9 * 0.82, Turret.servoPosFromTurretDeg(TurretConfig.MIN_TURRET_DEG), 1e-9);
        assertEquals(0.05 + 0.9 * 0.77, Turret.servo2PosFromTurretDeg(TurretConfig.MIN_TURRET_DEG), 1e-9);
        assertEquals(0.05 + 0.9 * 0.07, Turret.servoPosFromTurretDeg(TurretConfig.MAX_TURRET_DEG), 1e-9);
        assertEquals(0.05 + 0.9 * 0.03, Turret.servo2PosFromTurretDeg(TurretConfig.MAX_TURRET_DEG), 1e-9);
    }

    /** With straight ahead at the MIN end the turret reaches 0 to ~289 deg. */
    @Test
    public void reachableDegFor_cardinals() {
        assertEquals(0, Turret.reachableDegFor(30, 0), 1e-9);
        assertEquals(90, Turret.reachableDegFor(0, 90), 1e-9);
        assertEquals(90, Turret.reachableDegFor(0, -270), 1e-9);
        assertEquals(180, Turret.reachableDegFor(10, 180), 1e-9);
        assertEquals(180, Turret.reachableDegFor(10, -180), 1e-9);
        // Left is only reachable the long way round.
        assertEquals(270, Turret.reachableDegFor(0, -90), 1e-9);
        assertEquals(270, Turret.reachableDegFor(170, -90), 1e-9);
        // Crossing straight back does not swing the turret around.
        assertEquals(181, Turret.reachableDegFor(179, -179), 1e-9);
    }

    @Test
    public void deadZone_stopsAtTheNearestEndAndKeepsTheMiss() {
        double max = TurretConfig.MAX_TURRET_DEG;
        assertEquals(0, Turret.reachableDegFor(0, -10), 1e-9);
        assertEquals(-10, Turret.unclampedDegFor(0, -10), 1e-9);
        assertEquals(0, Turret.reachableDegFor(max, -10), 1e-9); // far closer to the other end: go there
        assertEquals(max, Turret.reachableDegFor(max, -65), 1e-9);
        assertEquals(295, Turret.unclampedDegFor(max, -65), 1e-9);
        // Middle of the dead zone: stay at the end it is already at.
        assertEquals(0, Turret.reachableDegFor(0, -36), 1e-9);
        assertEquals(max, Turret.reachableDegFor(max, -36), 1e-9);
    }
}
