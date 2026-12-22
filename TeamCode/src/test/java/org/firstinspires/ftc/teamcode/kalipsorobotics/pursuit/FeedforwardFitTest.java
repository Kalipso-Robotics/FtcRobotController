package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Random;

public class FeedforwardFitTest {
    private static final double KS = 0.7;
    private static final double KV = 0.004;
    private static final double KA = 0.0009;
    private static final double DT = 0.02;

    /** Simulates one test: volts(t) applied to the motor model, with noisy velocity readings. */
    private static void addRun(FeedforwardFit fit, double rampVoltsPerS, double stepVolts, double seconds, Random noise) {
        addRun(fit, rampVoltsPerS, stepVolts, seconds, noise, 1, 5);
    }

    /**
     * Like the above, but the loop runs readsPerUpdate times per odometry update, so each
     * velocity reading is seen readsPerUpdate times, as on the robot when the loop outruns odometry.
     */
    private static void addRun(FeedforwardFit fit, double rampVoltsPerS, double stepVolts, double seconds, Random noise,
                               int readsPerUpdate, double noiseMmS) {
        int n = (int) (seconds / DT);
        double[] t = new double[n * readsPerUpdate];
        double[] volts = new double[n * readsPerUpdate];
        double[] velocity = new double[n * readsPerUpdate];
        double v = 0;
        for (int i = 0; i < n; i++) {
            double appliedVolts = stepVolts + rampVoltsPerS * i * DT;
            double reading = v + noise.nextGaussian() * noiseMmS;
            for (int r = 0; r < readsPerUpdate; r++) {
                int j = i * readsPerUpdate + r;
                t[j] = i * DT + r * DT / readsPerUpdate;
                volts[j] = appliedVolts;
                velocity[j] = reading;
            }
            for (int s = 0; s < 100; s++) {
                double push = Math.abs(appliedVolts) - KS;
                double a = v == 0 && push <= 0 ? 0 : (appliedVolts - KS * Math.signum(appliedVolts) - KV * v) / KA;
                v += a * DT / 100;
            }
        }
        if (stepVolts == 0) {
            fit.addQuasistaticRun(t, volts, velocity);
        } else {
            fit.addDynamicRun(t, volts, velocity);
        }
    }

    /** The step tests' loop ran ~50x faster than odometry on the robot, which gave kS 5.8 and kA 0. */
    @Test
    public void repeatedReadingsFromAFastLoopDoNotSkewTheFit() {
        FeedforwardFit fit = new FeedforwardFit(50);
        Random noise = new Random(1);
        addRun(fit, 3, 0, 2, noise);
        addRun(fit, -3, 0, 2, noise);
        addRun(fit, 0, 6, 1, noise, 50, 5);
        addRun(fit, 0, -6, 1, noise, 50, 5);

        FeedforwardFit.Result result = fit.solve();
        assertEquals(KS, result.feedforward.kS, 0.1);
        assertEquals(KV, result.feedforward.kV, KV * 0.03);
        assertEquals(KA, result.feedforward.kA, KA * 0.15);
    }

    @Test
    public void quasistaticAndDynamicRunsRecoverTheConstants() {
        FeedforwardFit fit = new FeedforwardFit(50);
        Random noise = new Random(1);
        addRun(fit, 3, 0, 2, noise);
        addRun(fit, -3, 0, 2, noise);
        addRun(fit, 0, 6, 1, noise);
        addRun(fit, 0, -6, 1, noise);

        FeedforwardFit.Result result = fit.solve();
        assertEquals(KS, result.feedforward.kS, 0.1);
        assertEquals(KV, result.feedforward.kV, KV * 0.03);
        assertEquals(KA, result.feedforward.kA, KA * 0.15);
        assertTrue(result.rSquared > 0.98);
    }

    /** On the robot the step tests' speed readings jumped about 150 mm/s; kS and kV must not care. */
    @Test
    public void noisyStepTestsDoNotMoveKsOrKv() {
        FeedforwardFit fit = new FeedforwardFit(50);
        Random noise = new Random(2);
        addRun(fit, 1.5, 0, 4, noise);
        addRun(fit, -1.5, 0, 4, noise);
        addRun(fit, 0, 6, 1, noise, 1, 150);
        addRun(fit, 0, -6, 1, noise, 1, 150);

        FeedforwardFit.Result result = fit.solve();
        // Noise this large makes kA read low, which leaves some of the ramps' acceleration in kS.
        assertEquals(KS, result.feedforward.kS, 0.2);
        assertEquals(KV, result.feedforward.kV, KV * 0.03);
    }

    @Test
    public void tooFewSamplesGiveNoResult() {
        FeedforwardFit fit = new FeedforwardFit(50);
        assertNull(fit.solve());
        fit.addQuasistatic(3, 500, 0);
        fit.addQuasistatic(6, 1300, 0);
        fit.addQuasistatic(-3, -500, 0);
        assertNull("no step test, so no kA", fit.solve());
        fit.addDynamic(6, 600, 3000);
        assertTrue(fit.solve() != null);
    }
}
