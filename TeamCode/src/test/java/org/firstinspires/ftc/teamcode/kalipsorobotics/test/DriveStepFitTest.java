package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;

public class DriveStepFitTest {
    private static final double DT = 0.01;

    /** First-order rise v = plateau * (1 - exp(-t / tau)) until cutS, then constant deceleration decel until stopped. */
    private static List<DriveStepFit.Sample> syntheticRun(double plateau, double tau, double cutS, double decel) {
        List<DriveStepFit.Sample> samples = new ArrayList<>();
        double cutSpeed = plateau * (1 - Math.exp(-cutS / tau));
        double cutDistance = plateau * (cutS - tau * (1 - Math.exp(-cutS / tau)));
        double stopTime = cutSpeed / decel;
        for (int i = 0; i * DT <= cutS + 1e-9; i++) {
            double t = i * DT;
            double d = plateau * (t - tau * (1 - Math.exp(-t / tau)));
            samples.add(new DriveStepFit.Sample(t, d, plateau * (1 - Math.exp(-t / tau))));
        }
        for (int i = 1; i * DT <= stopTime + 0.3; i++) {
            double s = Math.min(i * DT, stopTime);
            samples.add(new DriveStepFit.Sample(cutS + i * DT,
                    cutDistance + cutSpeed * s - decel * s * s / 2, Math.max(0, cutSpeed - decel * s)));
        }
        return samples;
    }

    @Test
    public void recoversPlateauTauAndDecel_fromAFirstOrderRun() {
        Optional<DriveStepFit.StepResult> result = DriveStepFit.analyze(syntheticRun(1200, 0.15, 1.2, 3000), 1.2);
        assertTrue(result.isPresent());
        DriveStepFit.StepResult r = result.get();
        assertTrue(r.plateauReached);
        assertEquals(1200, r.plateauSpeedMmPerS, 1200 * 0.01);
        assertEquals(0.15, r.riseTimeS, 0.15 * 0.05);
        assertEquals(1200, r.cutSpeedMmPerS, 1200 * 0.01);
        assertEquals(3000, r.decelMmPerS2, 3000 * 0.02);
        assertEquals(1200.0 * 1200 / (2 * 3000), r.stopDistanceMm, 480 * 0.02);
    }

    @Test
    public void runCutByTheDistanceLimitBeforeThePlateau_isNotFlatButStillGivesBraking() {
        Optional<DriveStepFit.StepResult> result = DriveStepFit.analyze(syntheticRun(1200, 0.4, 0.3, 3000), 0.3);
        assertTrue(result.isPresent());
        DriveStepFit.StepResult r = result.get();
        assertFalse(r.plateauReached);
        assertTrue(Double.isNaN(r.riseTimeS));
        assertEquals(1200 * (1 - Math.exp(-0.3 / 0.4)), r.cutSpeedMmPerS, 20);
        assertEquals(3000, r.decelMmPerS2, 3000 * 0.02);
    }

    @Test
    public void tooFewSamples_givesNoResult() {
        List<DriveStepFit.Sample> run = syntheticRun(1200, 0.15, 1.2, 3000);
        assertFalse(DriveStepFit.analyze(run.subList(0, 5), 0.04).isPresent());
        assertFalse(DriveStepFit.analyze(run.subList(0, 121), 1.2).isPresent());
    }

    @Test
    public void runThatNeverStopped_givesNoResult() {
        List<DriveStepFit.Sample> run = syntheticRun(1200, 0.15, 1.2, 3000);
        assertFalse(DriveStepFit.analyze(run.subList(0, 125), 1.2).isPresent());
    }

    @Test
    public void isFlat_needsAFullWindowOfSteadySpeed() {
        List<DriveStepFit.Sample> run = syntheticRun(1200, 0.15, 1.2, 3000);
        assertFalse(DriveStepFit.isFlat(run, 0.1, 0.15, 0.08));
        assertFalse(DriveStepFit.isFlat(run, 0.3, 0.15, 0.08));
        assertTrue(DriveStepFit.isFlat(run, 1.2, 0.15, 0.08));
    }

    @Test
    public void fitStopping_recoversBothTermsFromSeveralRuns() {
        double k1 = 0.05;
        double k2 = 0.0002;
        List<DriveStepFit.StepResult> runs = new ArrayList<>();
        for (double v : new double[]{500, 800, 1100, 1500}) {
            runs.add(new DriveStepFit.StepResult(v, 0.15, true, v, k1 * v + k2 * v * v));
        }
        Optional<DriveStepFit.StoppingFit> fit = DriveStepFit.fitStopping(runs);
        assertTrue(fit.isPresent());
        assertEquals(k1, fit.get().k1, 1e-6);
        assertEquals(k2, fit.get().k2, 1e-9);
        assertEquals(k1 * 1000 + k2 * 1000 * 1000, fit.get().stopDistanceMm(1000), 1e-6);
    }

    @Test
    public void fitStopping_ofConstantDecelRuns_putsEverythingInTheSquaredTerm() {
        List<DriveStepFit.StepResult> runs = new ArrayList<>();
        for (double plateau : new double[]{600, 900, 1300}) {
            runs.add(DriveStepFit.analyze(syntheticRun(plateau, 0.15, 1.2, 3000), 1.2).get());
        }
        DriveStepFit.StoppingFit fit = DriveStepFit.fitStopping(runs).get();
        assertEquals(1.0 / (2 * 3000), fit.k2, 1.0 / (2 * 3000) * 0.05);
        assertEquals(0, fit.k1, 0.02);
    }

    @Test
    public void fitStopping_withTooFewOrIdenticalRuns_givesNoFit() {
        DriveStepFit.StepResult a = new DriveStepFit.StepResult(800, 0.15, true, 800, 100);
        assertFalse(DriveStepFit.fitStopping(Arrays.asList(a)).isPresent());
        assertFalse(DriveStepFit.fitStopping(Arrays.asList(a, a)).isPresent());
    }

    @Test
    public void runWithNoSampleJustBeforeTheCut_givesNoResult() {
        List<DriveStepFit.Sample> run = new ArrayList<>();
        for (DriveStepFit.Sample s : syntheticRun(1200, 0.15, 1.2, 3000)) {
            if (s.tS <= 1.0 || s.tS > 1.2) {
                run.add(s);
            }
        }
        assertFalse(DriveStepFit.analyze(run, 1.2).isPresent());
    }

    @Test
    public void fitLine_separatesStaticPowerFromTheVelocityGain() {
        double kS = 0.05;
        double kV = 0.0004;
        List<Double> speeds = Arrays.asList(875.0, 1375.0, 1875.0, 2375.0);
        List<Double> powers = new ArrayList<>();
        for (double v : speeds) {
            powers.add(kS + kV * v);
        }
        DriveStepFit.LineFit fit = DriveStepFit.fitLine(speeds, powers).get();
        assertEquals(kV, fit.slope, 1e-9);
        assertEquals(kS, fit.intercept, 1e-6);
        assertTrue("power / speed overstates the gain when there is static power", powers.get(0) / speeds.get(0) > kV * 1.1);
    }

    @Test
    public void fitLine_withOnePointOrEqualSpeeds_givesNoFit() {
        assertFalse(DriveStepFit.fitLine(Arrays.asList(900.0), Arrays.asList(0.4)).isPresent());
        assertFalse(DriveStepFit.fitLine(Arrays.asList(900.0, 900.0), Arrays.asList(0.4, 0.41)).isPresent());
    }
}
