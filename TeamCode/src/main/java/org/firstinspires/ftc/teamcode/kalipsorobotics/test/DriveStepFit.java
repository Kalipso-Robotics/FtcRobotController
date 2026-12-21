package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import java.util.List;
import java.util.Optional;

/**
 * Pure math for the open-loop drivetrain step test (DriveBrakeTuner). Pattern source: KfSweep (tuner math with no
 * hardware) and its desk test KfSweepTest.
 *
 * One run is a list of Samples that starts at the instant the step power is applied (t = 0, distance 0, speed 0)
 * and ends once the robot has stopped after the power was cut at cutTimeS. analyze() turns it into a StepResult.
 * fitStopping() fits d = k1*v + k2*v^2 through the (cut speed, stopping distance) pairs of several runs.
 * fitLine() fits power = intercept + slope * speed, which separates static power from the velocity gain.
 * Units: seconds, millimetres, millimetres per second, mm/s^2.
 */
public final class DriveStepFit {
    public static final double FLAT_WINDOW_S = 0.15;
    public static final double FLAT_TOLERANCE = 0.08; // (max - min) / mean over the window
    public static final double RISE_FRACTION = 0.632;
    static final int MIN_SAMPLES_BEFORE_CUT = 8;
    static final int MIN_SAMPLES_AFTER_CUT = 2;
    static final double STOPPED_FRACTION = 0.1; // the run must end below this share of the cut speed

    private DriveStepFit() {
    }

    public static final class Sample {
        public final double tS;
        public final double distanceMm;
        public final double speedMmPerS;

        public Sample(double tS, double distanceMm, double speedMmPerS) {
            this.tS = tS;
            this.distanceMm = distanceMm;
            this.speedMmPerS = speedMmPerS;
        }
    }

    public static final class StepResult {
        public final double plateauSpeedMmPerS;
        /** NaN when the run was cut before the speed went flat: the plateau and the rise time are not measured then. */
        public final double riseTimeS;
        public final boolean plateauReached;
        public final double cutSpeedMmPerS;
        public final double stopDistanceMm;
        public final double decelMmPerS2;

        public StepResult(double plateauSpeedMmPerS, double riseTimeS, boolean plateauReached,
                          double cutSpeedMmPerS, double stopDistanceMm) {
            this.plateauSpeedMmPerS = plateauSpeedMmPerS;
            this.riseTimeS = riseTimeS;
            this.plateauReached = plateauReached;
            this.cutSpeedMmPerS = cutSpeedMmPerS;
            this.stopDistanceMm = stopDistanceMm;
            this.decelMmPerS2 = cutSpeedMmPerS * cutSpeedMmPerS / (2 * stopDistanceMm);
        }
    }

    public static final class StoppingFit {
        public final double k1;
        public final double k2;

        public StoppingFit(double k1, double k2) {
            this.k1 = k1;
            this.k2 = k2;
        }

        public double stopDistanceMm(double speedMmPerS) {
            return k1 * speedMmPerS + k2 * speedMmPerS * speedMmPerS;
        }
    }

    public static final class LineFit {
        public final double slope;
        public final double intercept;

        public LineFit(double slope, double intercept) {
            this.slope = slope;
            this.intercept = intercept;
        }
    }

    /** True when the samples in (nowS - windowS, nowS] cover the whole window and their speed varies by at most tolerance of its mean. */
    public static boolean isFlat(List<Sample> samples, double nowS, double windowS, double tolerance) {
        double min = Double.POSITIVE_INFINITY;
        double max = Double.NEGATIVE_INFINITY;
        double sum = 0;
        int n = 0;
        double first = Double.POSITIVE_INFINITY;
        for (Sample s : samples) {
            if (s.tS > nowS || s.tS <= nowS - windowS) {
                continue;
            }
            min = Math.min(min, s.speedMmPerS);
            max = Math.max(max, s.speedMmPerS);
            sum += s.speedMmPerS;
            first = Math.min(first, s.tS);
            n++;
        }
        if (n < 2 || first > nowS - windowS * 0.8) {
            return false;
        }
        double mean = sum / n;
        return mean > 0 && (max - min) <= tolerance * mean;
    }

    /** Empty when the run has too few samples on either side of the cut, or the robot had not stopped when recording ended. */
    public static Optional<StepResult> analyze(List<Sample> samples, double cutTimeS) {
        int before = 0;
        int after = 0;
        for (Sample s : samples) {
            if (s.tS <= cutTimeS) {
                before++;
            } else {
                after++;
            }
        }
        if (before < MIN_SAMPLES_BEFORE_CUT || after < MIN_SAMPLES_AFTER_CUT) {
            return Optional.empty();
        }

        double cutSpeed = interpolate(samples, cutTimeS, true);
        double cutDistance = interpolate(samples, cutTimeS, false);
        Sample last = samples.get(samples.size() - 1);
        double stopDistance = last.distanceMm - cutDistance;
        if (cutSpeed <= 0 || stopDistance <= 0 || last.speedMmPerS > STOPPED_FRACTION * cutSpeed) {
            return Optional.empty();
        }

        double sum = 0;
        int n = 0;
        for (Sample s : samples) {
            if (s.tS <= cutTimeS && s.tS > cutTimeS - FLAT_WINDOW_S) {
                sum += s.speedMmPerS;
                n++;
            }
        }
        if (n == 0) {
            return Optional.empty(); // a loop stall left no sample in the window before the cut
        }
        double plateau = sum / n;
        boolean reached = isFlat(samples, cutTimeS, FLAT_WINDOW_S, FLAT_TOLERANCE);
        double rise = reached ? timeToReach(samples, RISE_FRACTION * plateau, cutTimeS) : Double.NaN;
        return Optional.of(new StepResult(plateau, rise, reached, cutSpeed, stopDistance));
    }

    /**
     * Least squares through the origin for d = k1*v + k2*v^2 over the runs' (cut speed, stop distance).
     * Empty with fewer than two runs, or when the speeds are too alike to tell the two terms apart.
     */
    public static Optional<StoppingFit> fitStopping(List<StepResult> runs) {
        if (runs.size() < 2) {
            return Optional.empty();
        }
        double s2 = 0;
        double s3 = 0;
        double s4 = 0;
        double sd1 = 0;
        double sd2 = 0;
        double maxV = 0;
        for (StepResult r : runs) {
            double v = r.cutSpeedMmPerS;
            double d = r.stopDistanceMm;
            s2 += v * v;
            s3 += v * v * v;
            s4 += v * v * v * v;
            sd1 += v * d;
            sd2 += v * v * d;
            maxV = Math.max(maxV, v);
        }
        double det = s2 * s4 - s3 * s3;
        if (maxV <= 0 || det <= 1e-9 * s2 * s4) {
            return Optional.empty();
        }
        return Optional.of(new StoppingFit((sd1 * s4 - sd2 * s3) / det, (s2 * sd2 - s3 * sd1) / det));
    }

    /**
     * Least squares y = intercept + slope * x. Empty with fewer than two points, or when the x values are too alike
     * to give a slope.
     */
    public static Optional<LineFit> fitLine(List<Double> xs, List<Double> ys) {
        int n = xs.size();
        if (n < 2 || ys.size() != n) {
            return Optional.empty();
        }
        double meanX = 0;
        double meanY = 0;
        for (int i = 0; i < n; i++) {
            meanX += xs.get(i) / n;
            meanY += ys.get(i) / n;
        }
        double sxx = 0;
        double sxy = 0;
        for (int i = 0; i < n; i++) {
            sxx += (xs.get(i) - meanX) * (xs.get(i) - meanX);
            sxy += (xs.get(i) - meanX) * (ys.get(i) - meanY);
        }
        if (sxx <= 1e-6 * n * meanX * meanX) {
            return Optional.empty();
        }
        double slope = sxy / sxx;
        return Optional.of(new LineFit(slope, meanY - slope * meanX));
    }

    private static double interpolate(List<Sample> samples, double tS, boolean speed) {
        Sample prev = samples.get(0);
        for (Sample s : samples) {
            if (s.tS >= tS) {
                double span = s.tS - prev.tS;
                double f = span <= 0 ? 1 : (tS - prev.tS) / span;
                double a = speed ? prev.speedMmPerS : prev.distanceMm;
                double b = speed ? s.speedMmPerS : s.distanceMm;
                return a + f * (b - a);
            }
            prev = s;
        }
        return speed ? prev.speedMmPerS : prev.distanceMm;
    }

    private static double timeToReach(List<Sample> samples, double speed, double untilS) {
        Sample prev = samples.get(0);
        for (Sample s : samples) {
            if (s.tS > untilS) {
                break;
            }
            if (s.speedMmPerS >= speed) {
                double dv = s.speedMmPerS - prev.speedMmPerS;
                double f = dv <= 0 ? 1 : (speed - prev.speedMmPerS) / dv;
                return prev.tS + f * (s.tS - prev.tS);
            }
            prev = s;
        }
        return Double.NaN;
    }
}
