package org.firstinspires.ftc.teamcode.kalipsorobotics.navigation;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Matrix;

import java.util.ArrayList;
import java.util.List;

/**
 * The math behind DriveSysIdTuner: turns logged (time, distance, motor power) samples into the
 * drivetrain feedforward constants of
 *
 *     power = K_S * sign(velocity) + K_V * velocity + K_A * acceleration
 *
 * 1. addRun(): for every sample, fit distance = c0 + c1*t + c2*t^2 to the samples within
 *    halfWindowSec before and after it. Velocity is c1 and acceleration is 2*c2 at that sample.
 *    Looking both ways in time means no lag, unlike a filter that only looks back.
 * 2. solve(): multiple linear regression (least squares) of power on sign(velocity), velocity
 *    and acceleration over the points of every run added so far.
 *
 * Units: seconds, mm, motor power (-1..1). So K_V is power per mm/s and K_A is power per mm/s^2,
 * the same as PurePursuitConfig. No robot classes in here, so it runs in unit tests.
 */
public class FeedforwardFit {

    /** One fitted data point: the power that was applied, and the velocity and acceleration measured then. */
    public static class DataPoint {
        public final double tSec, power, velocity, acceleration;

        DataPoint(double tSec, double power, double velocity, double acceleration) {
            this.tSec = tSec;
            this.power = power;
            this.velocity = velocity;
            this.acceleration = acceleration;
        }
    }

    public static class Result {
        public final double kS, kV, kA;
        /** 1 = the equation explains the data perfectly. Below about 0.95, look at the data before trusting it. */
        public final double rSquared;
        /** Typical miss of the equation, in motor power. */
        public final double rmsError;
        public final int points;

        Result(double kS, double kV, double kA, double rSquared, double rmsError, int points) {
            this.kS = kS;
            this.kV = kV;
            this.kA = kA;
            this.rSquared = rSquared;
            this.rmsError = rmsError;
            this.points = points;
        }

        /** A real drivetrain has friction >= 0 and positive K_V and K_A. Anything else means bad data. */
        public boolean isPhysical() {
            return kS >= 0 && kV > 0 && kA > 0;
        }
    }

    /** Fewest samples inside one window for its velocity/acceleration to be used. */
    private static final int MIN_WINDOW_SAMPLES = 5;
    /** Fewest points for solve() to return a result. */
    private static final int MIN_POINTS = 20;
    // Regression columns are sign, velocity in m/s and acceleration in m/s^2 so all three are
    // about the same size (keeps the 3x3 solve accurate). Converted back to mm at the end.
    private static final double MM_PER_M = 1000.0;

    private final List<DataPoint> points = new ArrayList<>();

    /**
     * Adds one run. The arrays hold only the samples taken while the motors were powered, oldest first.
     *
     * @param tSec          sample times, seconds, increasing
     * @param distanceMm    distance along the drive direction, mm (negative when driving backward)
     * @param power         motor power that was being applied at each sample
     * @param halfWindowSec how far before and after a sample to look when fitting its velocity/acceleration
     * @param minSpeed      mm/s: slower points are dropped (near standstill, friction doesn't follow the equation)
     * @return the points this run added (also kept for solve())
     */
    public List<DataPoint> addRun(double[] tSec, double[] distanceMm, double[] power,
                                  double halfWindowSec, double minSpeed) {
        List<DataPoint> added = new ArrayList<>();
        int n = tSec.length;
        if (n < MIN_WINDOW_SAMPLES) {
            return added;
        }
        double firstT = tSec[0], lastT = tSec[n - 1];
        int lo = 0, hi = 0; // window is samples lo..hi-1
        for (int i = 0; i < n; i++) {
            double t = tSec[i];
            // Only samples with a full window on both sides: a window cut off at the start or the
            // end of the run would be one-sided and biased.
            if (t - firstT < halfWindowSec || lastT - t < halfWindowSec) {
                continue;
            }
            while (tSec[lo] < t - halfWindowSec) lo++;
            if (hi < i) hi = i;
            while (hi < n && tSec[hi] <= t + halfWindowSec) hi++;
            // Enough samples, and some on each side (a gap in the data could leave one side empty).
            if (hi - lo < MIN_WINDOW_SAMPLES || i - lo < 2 || hi - 1 - i < 2) {
                continue;
            }

            // Least squares for distance = c0 + c1*s + c2*s^2, with s = time from this sample.
            double s1 = 0, s2 = 0, s3 = 0, s4 = 0, r0 = 0, r1 = 0, r2 = 0;
            for (int j = lo; j < hi; j++) {
                double s = tSec[j] - t;
                double d = distanceMm[j] - distanceMm[i]; // relative, so big distances don't lose precision
                s1 += s;
                s2 += s * s;
                s3 += s * s * s;
                s4 += s * s * s * s;
                r0 += d;
                r1 += s * d;
                r2 += s * s * d;
            }
            double[] c = solve3(new double[][]{{hi - lo, s1, s2}, {s1, s2, s3}, {s2, s3, s4}}, new double[]{r0, r1, r2});
            if (c == null) {
                continue; // e.g. repeated timestamps
            }
            double velocity = c[1];
            double acceleration = 2 * c[2];

            if (Math.abs(velocity) < minSpeed) {
                continue;
            }
            // Power and motion must point the same way (the motors are driving the robot, not fighting it).
            if (power[i] == 0 || Math.signum(power[i]) != Math.signum(velocity)) {
                continue;
            }
            added.add(new DataPoint(t, power[i], velocity, acceleration));
        }
        points.addAll(added);
        return added;
    }

    public int numPoints() {
        return points.size();
    }

    public void clear() {
        points.clear();
    }

    /**
     * Fits K_S, K_V and K_A to every point added so far.
     * Null if there are too few points, or the points can't tell the three constants apart
     * (for example every point has the same velocity).
     */
    public Result solve() {
        int n = points.size();
        if (n < MIN_POINTS) {
            return null;
        }
        // Normal equations (X^T X) k = X^T power, with columns X = {sign(v), v, a}.
        double[][] xtx = new double[3][3];
        double[] xty = new double[3];
        double[] x = new double[3];
        for (DataPoint p : points) {
            x[0] = Math.signum(p.velocity);
            x[1] = p.velocity / MM_PER_M;
            x[2] = p.acceleration / MM_PER_M;
            for (int r = 0; r < 3; r++) {
                for (int col = 0; col < 3; col++) {
                    xtx[r][col] += x[r] * x[col];
                }
                xty[r] += x[r] * p.power;
            }
        }
        double[] k = solve3(xtx, xty);
        if (k == null) {
            return null;
        }
        double kS = k[0], kV = k[1] / MM_PER_M, kA = k[2] / MM_PER_M;

        double meanPower = 0;
        for (DataPoint p : points) {
            meanPower += p.power;
        }
        meanPower /= n;
        double squaredError = 0, squaredTotal = 0;
        for (DataPoint p : points) {
            double predicted = kS * Math.signum(p.velocity) + kV * p.velocity + kA * p.acceleration;
            squaredError += (p.power - predicted) * (p.power - predicted);
            squaredTotal += (p.power - meanPower) * (p.power - meanPower);
        }
        double rSquared = squaredTotal > 0 ? 1 - squaredError / squaredTotal : 0;
        return new Result(kS, kV, kA, rSquared, Math.sqrt(squaredError / n), n);
    }

    /** Solves the 3x3 system a * x = b. Null if it has no single answer. */
    private static double[] solve3(double[][] a, double[] b) {
        // Scale each row and column by its diagonal first: an unsolvable system then shows up as
        // a determinant near 0 no matter what units the numbers are in.
        double[] scale = new double[3];
        for (int i = 0; i < 3; i++) {
            if (!(a[i][i] > 0)) {
                return null;
            }
            scale[i] = 1 / Math.sqrt(a[i][i]);
        }
        double[][] scaled = new double[3][3];
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                scaled[r][c] = a[r][c] * scale[r] * scale[c];
            }
        }
        double det = scaled[0][0] * (scaled[1][1] * scaled[2][2] - scaled[1][2] * scaled[2][1])
                - scaled[0][1] * (scaled[1][0] * scaled[2][2] - scaled[1][2] * scaled[2][0])
                + scaled[0][2] * (scaled[1][0] * scaled[2][1] - scaled[1][1] * scaled[2][0]);
        if (!(Math.abs(det) > 1e-9)) {
            return null;
        }
        Matrix inverse = new Matrix(scaled).inverse();
        double[] out = new double[3];
        for (int r = 0; r < 3; r++) {
            double sum = 0;
            for (int c = 0; c < 3; c++) {
                sum += inverse.get(r, c) * scale[c] * b[c];
            }
            out[r] = sum * scale[r];
            if (!Double.isFinite(out[r])) {
                return null;
            }
        }
        return out;
    }
}

