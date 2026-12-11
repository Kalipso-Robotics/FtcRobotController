package org.firstinspires.ftc.teamcode.kalipsorobotics.test.turret;

import java.util.List;

/**
 * Fits for TurretAimCalibration. Each sample is one sighting: the robot was at (x, y, theta), the turret was hand-aimed
 * at the target until it really pointed at it (manualDeg, the turret angle that was commanded), and the code said the
 * turret should be at computedDeg for that pose. No hardware in here, so it is unit-tested.
 *
 * Three explanations are fitted to the (computed -> manual) data and compared by the RMS error they leave:
 *  - CONSTANT: manual = computed + c. A servo zero error. The same at every heading.
 *  - SCALE:    manual = m * computed + c. The real degrees per servo degree are off (servo range or gearing).
 *              It grows with how far the turret has swung, and with distance to the target.
 *  - PIVOT:    the turret pivot is not where TurretConfig.ROBOT_REL_TURRET_POINT says (px, py in the robot frame, mm).
 *              The error depends on the robot's heading, and is the same size in mm at any distance.
 */
public final class TurretAimFit {
    private TurretAimFit() {
    }

    public static final class Sample {
        public final double x, y, thetaRad, targetX, targetY, computedDeg, manualDeg;

        public Sample(double x, double y, double thetaRad, double targetX, double targetY, double computedDeg, double manualDeg) {
            this.x = x;
            this.y = y;
            this.thetaRad = thetaRad;
            this.targetX = targetX;
            this.targetY = targetY;
            this.computedDeg = computedDeg;
            this.manualDeg = manualDeg;
        }
    }

    public static final class ConstantFit {
        public double offsetDeg; // manual - computed, on average
        public double rmsDeg;    // what is left after taking the offset out
        public double rawRmsDeg; // the error as it is now, with no correction
    }

    public static final class ScaleFit {
        public boolean valid;    // needs samples that span enough turret angle
        public double slope;     // manual = slope * computed + offsetDeg
        public double offsetDeg;
        public double rmsDeg;
    }

    public static final class PivotFit {
        public double pivotX, pivotY; // robot frame, mm (x forward, y left in the odometry's own frame)
        public double offsetDeg;
        public double rmsDeg;
    }

    /**
     * Pivot along the robot's forward axis only (py = 0, as in the CAD). One position + one offset, the same number of
     * unknowns as SCALE, so with 3 or more sightings the two can be compared fairly.
     */
    public static PivotFit fitAxisPivot(List<Sample> samples) {
        PivotFit best = new PivotFit();
        best.rmsDeg = Double.MAX_VALUE;
        if (samples.isEmpty()) {
            return best;
        }
        double[] c = new double[1];
        for (double px = -400; px <= 400; px += 1) {
            double rms = evalPivot(samples, px, 0, c);
            if (rms < best.rmsDeg) {
                best.rmsDeg = rms;
                best.pivotX = px;
                best.offsetDeg = c[0];
            }
        }
        double center = best.pivotX;
        for (double px = center - 1; px <= center + 1 + 1e-9; px += 0.01) {
            double rms = evalPivot(samples, px, 0, c);
            if (rms < best.rmsDeg) {
                best.rmsDeg = rms;
                best.pivotX = px;
                best.offsetDeg = c[0];
            }
        }
        best.pivotY = 0;
        return best;
    }

    /** What two sightings (heading 0 and heading 180) tell you. */
    public static final class TwoPoint {
        public double errA, errB;          // manual - computed at each sighting, degrees
        public double deltaErrDeg;         // errB - errA: how much the error changed between the two headings
        public boolean scaleValid;         // the two computed angles are far enough apart
        public double scaleSlope;          // manual = slope * computed + scaleOffsetDeg
        public double scaleOffsetDeg;
        public double pivotX;              // pivot along the robot's forward axis (y = 0) that explains both sightings, mm
        public double pivotOffsetDeg;
        public double pivotResidualDeg;    // how well one pivot position + one offset matches both (0 = exactly)
        public double meanErrDeg;          // (errA + errB) / 2
    }

    /**
     * Two sightings cannot tell scale from pivot, so both explanations are solved exactly and reported side by side:
     * SCALE (slope + offset fit both points) and PIVOT along the robot's forward axis (py = 0, as in the CAD).
     */
    public static TwoPoint fitTwoPoints(Sample a, Sample b) {
        TwoPoint t = new TwoPoint();
        t.errA = wrapDeg(a.manualDeg - a.computedDeg);
        t.errB = wrapDeg(b.manualDeg - b.computedDeg);
        t.deltaErrDeg = t.errB - t.errA;
        t.meanErrDeg = (t.errA + t.errB) / 2;

        double xa = a.computedDeg, xb = b.computedDeg;
        double ya = xa + t.errA, yb = xb + t.errB; // unwrapped next to the computed angle
        if (Math.abs(xb - xa) >= 20) {
            t.scaleValid = true;
            t.scaleSlope = (yb - ya) / (xb - xa);
            t.scaleOffsetDeg = ya - t.scaleSlope * xa;
        }

        double bestPx = 0, bestGap = Double.MAX_VALUE;
        for (double px = -400; px <= 400; px += 1) {
            double gap = pivotGap(a, b, px);
            if (gap < bestGap) {
                bestGap = gap;
                bestPx = px;
            }
        }
        double lo = bestPx - 1;
        for (double px = lo; px <= bestPx + 1 + 1e-9; px += 0.01) {
            double gap = pivotGap(a, b, px);
            if (gap < bestGap) {
                bestGap = gap;
                bestPx = px;
            }
        }
        t.pivotX = bestPx;
        t.pivotResidualDeg = bestGap;
        t.pivotOffsetDeg = (pivotResidual(a, bestPx) + pivotResidual(b, bestPx)) / 2;
        return t;
    }

    private static double pivotResidual(Sample s, double px) {
        double cos = Math.cos(s.thetaRad), sin = Math.sin(s.thetaRad);
        double pivotX = s.x + px * cos;
        double pivotY = s.y + px * sin;
        double predictedDeg = Math.toDegrees(Math.atan2(s.targetY - pivotY, s.targetX - pivotX) - s.thetaRad);
        return wrapDeg(s.manualDeg - predictedDeg);
    }

    private static double pivotGap(Sample a, Sample b, double px) {
        return Math.abs(pivotResidual(a, px) - pivotResidual(b, px));
    }

    /** Wraps to [-180, 180). */
    public static double wrapDeg(double deg) {
        return ((deg + 180) % 360 + 360) % 360 - 180;
    }

    public static ConstantFit fitConstant(List<Sample> samples) {
        ConstantFit fit = new ConstantFit();
        int n = samples.size();
        if (n == 0) {
            return fit;
        }
        double sum = 0;
        for (Sample s : samples) {
            sum += wrapDeg(s.manualDeg - s.computedDeg);
        }
        fit.offsetDeg = sum / n;
        double sq = 0, rawSq = 0;
        for (Sample s : samples) {
            double r = wrapDeg(s.manualDeg - s.computedDeg);
            sq += (r - fit.offsetDeg) * (r - fit.offsetDeg);
            rawSq += r * r;
        }
        fit.rmsDeg = Math.sqrt(sq / n);
        fit.rawRmsDeg = Math.sqrt(rawSq / n);
        return fit;
    }

    public static ScaleFit fitScale(List<Sample> samples) {
        ScaleFit fit = new ScaleFit();
        int n = samples.size();
        if (n < 3) {
            return fit;
        }
        double[] x = new double[n];
        double[] y = new double[n];
        double mx = 0, my = 0;
        for (int i = 0; i < n; i++) {
            Sample s = samples.get(i);
            x[i] = s.computedDeg;
            y[i] = s.computedDeg + wrapDeg(s.manualDeg - s.computedDeg); // unwrapped next to x
            mx += x[i];
            my += y[i];
        }
        mx /= n;
        my /= n;
        double sxx = 0, sxy = 0;
        for (int i = 0; i < n; i++) {
            sxx += (x[i] - mx) * (x[i] - mx);
            sxy += (x[i] - mx) * (y[i] - my);
        }
        if (sxx / n < 25) { // under 5 deg of spread: the slope would just be noise
            return fit;
        }
        fit.valid = true;
        fit.slope = sxy / sxx;
        fit.offsetDeg = my - fit.slope * mx;
        double sq = 0;
        for (int i = 0; i < n; i++) {
            double r = y[i] - (fit.slope * x[i] + fit.offsetDeg);
            sq += r * r;
        }
        fit.rmsDeg = Math.sqrt(sq / n);
        return fit;
    }

    /** Grid search over the pivot position (mm, robot frame); the best constant offset is taken out for every candidate. */
    public static PivotFit fitPivot(List<Sample> samples) {
        PivotFit best = new PivotFit();
        best.rmsDeg = Double.MAX_VALUE;
        if (samples.isEmpty()) {
            return best;
        }
        double[] c = new double[1];
        double bestX = 0, bestY = 0;
        search(samples, -250, 250, 5, best, c);
        bestX = best.pivotX;
        bestY = best.pivotY;
        search(samples, bestX - 5, bestX + 5, 1, bestY - 5, bestY + 5, best, c);
        bestX = best.pivotX;
        bestY = best.pivotY;
        search(samples, bestX - 1, bestX + 1, 0.1, bestY - 1, bestY + 1, best, c);
        return best;
    }

    private static void search(List<Sample> samples, double lo, double hi, double step, PivotFit best, double[] c) {
        search(samples, lo, hi, step, lo, hi, best, c);
    }

    private static void search(List<Sample> samples, double xLo, double xHi, double step, double yLo, double yHi,
                               PivotFit best, double[] c) {
        for (double px = xLo; px <= xHi + 1e-9; px += step) {
            for (double py = yLo; py <= yHi + 1e-9; py += step) {
                double rms = evalPivot(samples, px, py, c);
                if (rms < best.rmsDeg) {
                    best.rmsDeg = rms;
                    best.pivotX = px;
                    best.pivotY = py;
                    best.offsetDeg = c[0];
                }
            }
        }
    }

    /** RMS error of a pivot guess, with the best constant offset taken out (written to outOffset[0]). */
    static double evalPivot(List<Sample> samples, double px, double py, double[] outOffset) {
        int n = samples.size();
        double[] r = new double[n];
        double sum = 0;
        for (int i = 0; i < n; i++) {
            Sample s = samples.get(i);
            double cos = Math.cos(s.thetaRad), sin = Math.sin(s.thetaRad);
            double pivotX = s.x + px * cos - py * sin;
            double pivotY = s.y + px * sin + py * cos;
            double predictedDeg = Math.toDegrees(Math.atan2(s.targetY - pivotY, s.targetX - pivotX) - s.thetaRad);
            r[i] = wrapDeg(s.manualDeg - predictedDeg);
            sum += r[i];
        }
        double mean = sum / n;
        double sq = 0;
        for (int i = 0; i < n; i++) {
            sq += (r[i] - mean) * (r[i] - mean);
        }
        outOffset[0] = mean;
        return Math.sqrt(sq / n);
    }
}
