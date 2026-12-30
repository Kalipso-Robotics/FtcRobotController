package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KMotor;
import org.junit.After;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterInterpolationConfig;
import org.junit.Test;

public class ShooterPowerTest {
    private static final long MS = 1_000_000L;
    private final double savedExponent = ShooterConfig.VOLTAGE_COMP_EXPONENT;

    @After
    public void restoreExponent() {
        ShooterConfig.VOLTAGE_COMP_EXPONENT = savedExponent;
    }

    /** Worked by hand at 1.1: 10 V needs 1.2221x the power, 13.8 V needs 0.8575x. 12 V is always unchanged. */
    @Test
    public void exponentSetsHowStronglyTheBatteryIsCorrected() {
        ShooterConfig.VOLTAGE_COMP_EXPONENT = 1.1;
        assertEquals(0.6110, KMotor.shapePower(0.5, 10), 1e-4);
        assertEquals(0.4287, KMotor.shapePower(0.5, 13.8), 1e-4);
        assertEquals(0.5, KMotor.shapePower(0.5, 12), 1e-12);
        assertEquals("still full power at the limit", 1, KMotor.shapePower(0.95, 10), 0);
        ShooterConfig.VOLTAGE_COMP_EXPONENT = 0;
        assertEquals("0 = off", 0.5, KMotor.shapePower(0.5, 10), 0);
    }

    @Test
    public void fullPowerReachesTheMotorAbove12Volts() {
        ShooterConfig.VOLTAGE_COMP_EXPONENT = 1;
        assertEquals(1, KMotor.shapePower(1.5, 13.8), 1e-12);
        assertEquals(0.5 * 12 / 13.8, KMotor.shapePower(0.5, 13.8), 1e-12);
    }

    @Test
    public void sameAsTheOldRuleAtOrBelow12Volts() {
        ShooterConfig.VOLTAGE_COMP_EXPONENT = 1; // the old rule was a plain 12 / volts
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

    /** 3-4-5 triangle: the robot is at (300, 400) from the goal. */
    @Test
    public void distanceRateIsTheSpeedAwayFromTheGoal() {
        Point goal = new Point(1000, 2000);
        assertEquals("straight away", 1000, Shooter.distanceRate(driving(0.6, 0.8), goal), 1e-6);
        assertEquals("straight at it", -1000, Shooter.distanceRate(driving(-0.6, -0.8), goal), 1e-6);
        assertEquals("sideways", 0, Shooter.distanceRate(driving(-0.8, 0.6), goal), 1e-6);
        assertEquals("along x only", 600, Shooter.distanceRate(driving(1, 0), goal), 1e-6);
    }

    /** At (1300, 2400), velocity in mm per ms. */
    private static PositionHistory.Motion driving(double vx, double vy) {
        return new PositionHistory.Motion(0, 1300, 2400, 0, vx, vy, 0, 0, 0, 0);
    }

    @Test
    public void feedBoost_neverStartsAStoppedWheel_orPassesMaxRps() {
        org.junit.Assert.assertEquals(0, Shooter.boostedTarget(0, 2), 0);
        org.junit.Assert.assertEquals(56, Shooter.boostedTarget(54, 2), 1e-9);
        org.junit.Assert.assertEquals(ShooterInterpolationConfig.MAX_RPS, Shooter.boostedTarget(ShooterInterpolationConfig.MAX_RPS - 1, 2), 1e-9);
    }
}
