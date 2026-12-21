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
        int n = (int) (seconds / DT);
        double[] t = new double[n];
        double[] volts = new double[n];
        double[] velocity = new double[n];
        double v = 0;
        for (int i = 0; i < n; i++) {
            t[i] = i * DT;
            volts[i] = stepVolts + rampVoltsPerS * t[i];
            velocity[i] = v + noise.nextGaussian() * 5;
            for (int s = 0; s < 100; s++) {
                double push = Math.abs(volts[i]) - KS;
                double a = v == 0 && push <= 0 ? 0 : (volts[i] - KS * Math.signum(volts[i]) - KV * v) / KA;
                v += a * DT / 100;
            }
        }
        fit.addRun(t, volts, velocity);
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

    @Test
    public void tooFewSamplesGiveNoResult() {
        FeedforwardFit fit = new FeedforwardFit(50);
        assertNull(fit.solve());
        fit.add(3, 500, 0);
        fit.add(6, 1300, 0);
        assertNull(fit.solve());
    }
}
