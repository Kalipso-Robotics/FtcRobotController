package org.firstinspires.ftc.teamcode.kalipsorobotics.modules;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMechInterlockTest;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;
import org.junit.Test;

public class TurretTest {

    @Test
    public void gearRatio_matchesCad() {
        assertEquals(1.4881, TurretConfig.TURRET_DEG_PER_SERVO_DEG, 1e-4);
    }

    @Test
    public void lag_countsDownAtTheTurretsSpeed() {
        Turret turret = new Turret(new KServo(FlowerMechInterlockTest.fakeServo(), 400, TurretConfig.SERVO_RANGE_DEG, 0, false));
        turret.setAngleDeg(100);
        long now = System.nanoTime();
        assertEquals(100, turret.lagDegAt(now), 5);
        double atNow = turret.lagDegAt(now);
        assertEquals(atNow - 0.1 * SOTMConfig.GUARD_TURRET_SPEED_DEG_S, turret.lagDegAt(now + 100_000_000L), 1e-6);
        assertEquals(0, turret.lagDegAt(now + 2_000_000_000L), 1e-9);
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
        double inside = (TurretConfig.MIN_TURRET_DEG + TurretConfig.MAX_TURRET_DEG) / 2;
        assertEquals(inside, Turret.clampTurretDeg(inside), 1e-12);
    }

    @Test
    public void servoPos_staysInsideZeroToOne() {
        for (double deg = -360; deg <= 360; deg += 5) {
            double pos = Turret.servoPosFromTurretDeg(Turret.clampTurretDeg(deg));
            assertTrue("deg=" + deg + " pos=" + pos, pos >= 0 && pos <= 1);
        }
    }

    /** The zero in TurretConfig is straight ahead (odometry side) on both servos, and lower numbers turn the turret clockwise. */
    @Test
    public void zero_isStraightAheadAndGoesDownClockwise() {
        assertEquals(TurretConfig.SERVO_1_ZERO, Turret.servoPosFromTurretDeg(0), 1e-9);
        assertEquals(TurretConfig.SERVO_2_ZERO, Turret.servo2PosFromTurretDeg(0), 1e-9);
        // From the gears, not the limits: 355 * 1.4881 = 528.3 turret deg per 1.0 of servo position
        assertEquals(TurretConfig.SERVO_1_ZERO - 90 / 528.27, TurretConfig.servo1TunerPos(90), 1e-4);
    }

    /** The same number must mean the same place in ServoPosTuner and Turret, inside the limits. */
    @Test
    public void tunerAndTurret_agreeAcrossTheWholeRange() {
        for (double deg = TurretConfig.MIN_TURRET_DEG; deg <= TurretConfig.MAX_TURRET_DEG; deg += 7.5) {
            double pos1 = TurretConfig.servo1TunerPos(deg), pos2 = TurretConfig.servo2TunerPos(deg);
            assertEquals(pos1, Turret.servoPosFromTurretDeg(deg), 1e-9);
            assertEquals(pos2, Turret.servo2PosFromTurretDeg(deg), 1e-9);
            assertEquals(deg, TurretConfig.servo1Deg(pos1), 1e-9);
            assertTrue("deg=" + deg, pos1 >= TurretConfig.TUNER_MIN - 1e-9 && pos1 <= TurretConfig.TUNER_MAX + 1e-9);
            assertEquals("turret2 at the same turret angle, deg=" + deg, deg, TurretConfig.servo2Deg(pos2), 1e-9);
            assertTrue("turret2 inside the servo's range, deg=" + deg, pos2 >= 0 && pos2 <= 1);
        }
    }

    /** The zero is halfway between the ends, so the turret reaches the back both ways and only wraps there. */
    @Test
    public void reachableDegFor_turnsBothWaysAndWrapsAtTheBack() {
        assertEquals(TurretConfig.SERVO_1_ZERO, TurretConfig.SERVO_2_ZERO, 1e-9);
        assertEquals(TurretConfig.SERVO_1_ZERO, (TurretConfig.TUNER_MIN + TurretConfig.TUNER_MAX) / 2, 1e-9);
        assertEquals(-176.97, TurretConfig.MIN_TURRET_DEG, 0.01);
        assertEquals(176.97, TurretConfig.MAX_TURRET_DEG, 0.01);
        assertEquals(90, Turret.reachableDegFor(0, 90), 1e-9);
        assertEquals(-90, Turret.reachableDegFor(0, -90), 1e-9);
        assertEquals(-170, Turret.reachableDegFor(170, -170), 1e-9); // all the way round, not past the end
        assertEquals(10, Turret.reachableDegFor(-10, 10), 1e-9);     // straight through the front
    }

    /** Auto-align's path at every robot heading: both servos always turn by the same amount, on target when reachable. */
    @Test
    public void autoAlign_bothServosAgreeAndPointAtTheTarget() {
        double turretDeg = 0;
        for (int heading = -360; heading <= 360; heading += 5) {
            double aimDeg = Math.toDegrees(TurretAutoAlign.calculateTargetAngleRad(Math.toRadians(40), Math.toRadians(heading), 0));
            double wantDeg = Turret.unclampedDegFor(turretDeg, aimDeg);
            turretDeg = Turret.clampTurretDeg(wantDeg);
            double servo1Moved = (Turret.servoPosFromTurretDeg(turretDeg) - TurretConfig.SERVO_ZERO_POS) * TurretConfig.SERVO_DIRECTION;
            double servo2Moved = (Turret.servo2PosFromTurretDeg(turretDeg) - TurretConfig.SERVO_2_ZERO_POS) * TurretConfig.SERVO_2_DIRECTION;
            assertEquals("heading=" + heading, servo1Moved, servo2Moved, 1e-9);
            if (wantDeg == turretDeg) {
                assertEquals("heading=" + heading, 1, Math.cos(Math.toRadians(turretDeg + heading - 40)), 1e-9);
            }
        }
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
