package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KMotor;
import org.junit.Test;

public class ShooterPowerTest {
    private static final long MS = 1_000_000L;

    @Test
    public void fullPowerReachesTheMotorAbove12Volts() {
        assertEquals(1, KMotor.shapePower(1.5, 13.8), 1e-12);
        assertEquals(0.5 * 12 / 13.8, KMotor.shapePower(0.5, 13.8), 1e-12);
    }

    @Test
    public void sameAsTheOldRuleAtOrBelow12Volts() {
        for (double volts : new double[]{10, 11, 12}) {
            for (double raw = 0; raw <= 2; raw += 0.05) {
                double old = Math.min(1, Math.min(raw, 1) * 12 / volts);
                assertEquals(old, KMotor.shapePower(raw, volts), 1e-12);
            }
        }
    }

    @Test
    public void neverBrakesAndIgnoresAnUnreadVoltage() {
        assertEquals(0, KMotor.shapePower(-0.3, 12.5), 0);
        assertEquals(0.4, KMotor.shapePower(0.4, 0), 0);
    }

    /** Last rate after feeding target(ms) every loopMs until endMs. */
    private static double rateOf(Shooter.TargetRate r, java.util.function.DoubleUnaryOperator target, int loopMs, int endMs) {
        double rate = 0;
        for (int t = 0; t <= endMs; t += loopMs) {
            rate = r.update(t * MS, target.applyAsDouble(t));
        }
        return rate;
    }

    @Test
    public void rampReadsItsSlope() {
        for (int loop : new int[]{5, 20, 45, 70}) {
            assertEquals(6, rateOf(new Shooter.TargetRate(), t -> 30 + 0.006 * t, loop, 60 + 2 * loop), 0.3);
            assertEquals(-6, rateOf(new Shooter.TargetRate(), t -> 30 - 0.006 * t, loop, 60 + 2 * loop), 0.3);
        }
    }

    @Test
    public void secondCallInOneCycleGivesTheSameRate() {
        Shooter.TargetRate r = new Shooter.TargetRate();
        for (int t = 0; t <= 200; t += 20) {
            double target = 30 + 0.006 * t;
            double first = r.update(t * MS, target);
            assertEquals(first, r.update(t * MS + 2 * MS, target), 0.3);
        }
    }

    @Test
    public void jumpsAndSteadyTargetsAddNothing() {
        Shooter.TargetRate r = new Shooter.TargetRate();
        for (int t = 0; t <= 400; t += 20) {
            assertEquals("t=" + t, 0, r.update(t * MS, t < 200 ? 0 : 40), 0);
        }
    }

    @Test
    public void resetOrALongGapForgetsTheOldTarget() {
        Shooter.TargetRate r = new Shooter.TargetRate();
        rateOf(r, t -> 30 + 0.006 * t, 20, 100);
        r.reset();
        assertEquals(0, r.update(120 * MS, 31), 0);
        rateOf(r, t -> 30, 20, 100);
        assertEquals(0, r.update(1100 * MS, 45), 0); // 1 s without a call: not a 15 RPS/s ramp
    }
}
