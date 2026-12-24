package org.firstinspires.ftc.teamcode.kalipsorobotics.modules;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.junit.Test;

public class TurretTest {

    @Test
    public void gearRatio_matchesCad() {
        assertEquals(1.4881, TurretConfig.TURRET_DEG_PER_SERVO_DEG, 1e-4);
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
        assertEquals(0.05 + 0.9 * 0.82, Turret.servoPosFromTurretDeg(-TurretConfig.TUNER_ZERO * TurretConfig.TUNER_TRAVEL_DEG), 1e-9);
        assertEquals(0.05 + 0.9 * 0.77, Turret.servo2PosFromTurretDeg(-TurretConfig.TUNER_ZERO * TurretConfig.TUNER_TRAVEL_DEG), 1e-9);
        assertEquals(0.05 + 0.9 * 0.07, Turret.servoPosFromTurretDeg((1 - TurretConfig.TUNER_ZERO) * TurretConfig.TUNER_TRAVEL_DEG), 1e-9);
        assertEquals(0.05 + 0.9 * 0.03, Turret.servo2PosFromTurretDeg((1 - TurretConfig.TUNER_ZERO) * TurretConfig.TUNER_TRAVEL_DEG), 1e-9);
    }

    /** The numbers the tuning OpModes print must be the ones TurretConfig takes. */
    @Test
    public void tunerNumbers_roundTrip() {
        assertEquals(0.77, TurretConfig.turretToTunerPos(TurretConfig.SERVO_2_MIN_POS, TurretConfig.SERVO_2_TUNER_REVERSED), 1e-9);
        assertEquals(0.03, TurretConfig.turretToTunerPos(TurretConfig.SERVO_2_MAX_POS, TurretConfig.SERVO_2_TUNER_REVERSED), 1e-9);
        // Straight ahead found 10 deg to the right of today's zero moves TUNER_ZERO by 10 deg of travel.
        assertEquals(TurretConfig.TUNER_ZERO + 10 / TurretConfig.TUNER_TRAVEL_DEG,
                TurretConfig.tunerZeroFor(Turret.servoPosFromTurretDeg(10)), 1e-9);
    }

    /** The wiring wraps at straight back: left is left, right is right, never more than 180 either way. */
    @Test
    public void reachableDegFor_wrapsAt180() {
        assertEquals(90, Turret.reachableDegFor(0, 90), 1e-9);
        assertEquals(-90, Turret.reachableDegFor(0, -90), 1e-9);
        assertEquals(90, Turret.reachableDegFor(0, -270), 1e-9);
        assertEquals(-90, Turret.reachableDegFor(0, 270), 1e-9);
        // 2026-12-24 video: the Hive 63 left, asked for as 297, is reached by turning 63 left.
        assertEquals(-63, Turret.reachableDegFor(0, 297), 1e-9);
        // From 170 right to 170 left: round the front, not through straight back.
        assertEquals(-170, Turret.reachableDegFor(170, -170), 1e-9);
        assertTrue(TurretConfig.MIN_TURRET_DEG >= -180 && TurretConfig.MAX_TURRET_DEG <= 180);
        assertTrue(TurretConfig.MIN_TURRET_DEG < -170 && TurretConfig.MAX_TURRET_DEG > 170);
    }

    /** Auto-align's path at every robot heading: both servos always sit at the same part of their travel, on target when reachable. */
    @Test
    public void autoAlign_bothServosAgreeAndPointAtTheTarget() {
        double turretDeg = 0;
        for (int heading = -360; heading <= 360; heading += 5) {
            double aimDeg = Math.toDegrees(TurretAutoAlign.calculateTargetAngleRad(Math.toRadians(40), Math.toRadians(heading), 0));
            double wantDeg = Turret.unclampedDegFor(turretDeg, aimDeg);
            turretDeg = Turret.clampTurretDeg(wantDeg);
            double travel1 = (Turret.servoPosFromTurretDeg(turretDeg) - TurretConfig.SERVO_MIN_POS) / (TurretConfig.SERVO_MAX_POS - TurretConfig.SERVO_MIN_POS);
            double travel2 = (Turret.servo2PosFromTurretDeg(turretDeg) - TurretConfig.SERVO_2_MIN_POS) / (TurretConfig.SERVO_2_MAX_POS - TurretConfig.SERVO_2_MIN_POS);
            assertEquals("heading=" + heading, travel1, travel2, 1e-9);
            assertTrue("heading=" + heading, travel1 > -1e-9 && travel1 < 1 + 1e-9);
            if (wantDeg == turretDeg) {
                assertEquals("heading=" + heading, 1, Math.cos(Math.toRadians(turretDeg + heading - 40)), 1e-9);
            }
        }
    }

    /** The gap at straight back: stay at the end it is at, and report how far off that is. */
    @Test
    public void gapAtTheBack_staysAtTheEndItIsAt() {
        double min = TurretConfig.MIN_TURRET_DEG, max = TurretConfig.MAX_TURRET_DEG;
        double inGap = (max + min + 360) / 2;
        assertEquals(max, Turret.reachableDegFor(max, inGap), 1e-9);
        assertEquals(inGap, Turret.unclampedDegFor(max, inGap), 1e-9);
        assertEquals(min, Turret.reachableDegFor(min, inGap), 1e-9);
        assertEquals(inGap - 360, Turret.unclampedDegFor(min, inGap), 1e-9);
    }

    /** From every angle to every heading: on target whenever any turn of it is reachable, by the shortest reachable way. */
    @Test
    public void wrapping_matchesBruteForce() {
        double min = TurretConfig.MIN_TURRET_DEG, max = TurretConfig.MAX_TURRET_DEG;
        for (double from = min; from <= max; from += 1.7) {
            for (double heading = -720; heading <= 720; heading += 0.9) {
                double best = Double.NaN;
                for (int turn = -4; turn <= 4; turn++) {
                    double option = heading + 360 * turn;
                    if (option < min || option > max) continue;
                    if (Double.isNaN(best) || Math.abs(option - from) < Math.abs(best - from)) best = option;
                }
                String at = "from=" + from + " heading=" + heading;
                double want = Turret.unclampedDegFor(from, heading);
                double got = Turret.reachableDegFor(from, heading);
                assertTrue(at, got >= min && got <= max);
                assertEquals(at, 1, Math.cos(Math.toRadians(want - heading)), 1e-9); // the reported miss is a true one
                if (!Double.isNaN(best)) assertEquals(at, best, got, 1e-6);
            }
        }
    }

    /** Aim shaking +-1 deg anywhere around the circle, the gap included, never swings the turret back and forth. */
    @Test
    public void shakingAim_swingsRoundAtMostOnce() {
        for (double center = -180; center <= 180; center += 0.25) {
            double turretDeg = Turret.reachableDegFor(90, center);
            int swings = 0;
            for (int i = 0; i < 40; i++) {
                double next = Turret.reachableDegFor(turretDeg, center + (i % 2 == 0 ? 1 : -1));
                if (Math.abs(next - turretDeg) > 180) swings++;
                turretDeg = next;
            }
            assertTrue("center=" + center + " swings=" + swings, swings <= 1);
        }
    }
}
