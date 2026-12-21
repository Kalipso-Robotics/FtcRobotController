package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

/** Least-squares fit of V = kS*sgn(v) + kV*v + kA*a to the samples of the system identification tests. */
public final class FeedforwardFit {
    public static final class Result {
        public final DriveFeedforward feedforward;
        public final double rSquared;

        Result(DriveFeedforward feedforward, double rSquared) {
            this.feedforward = feedforward;
            this.rSquared = rSquared;
        }
    }

    private static final int SMOOTHING_HALF_WINDOW = 2;

    private final double minSpeed;
    private final double[][] xtx = new double[3][3];
    private final double[] xty = new double[3];
    private double sumVolts;
    private double sumVoltsSquared;
    private int count;

    /** Samples slower than minSpeed are dropped, because static friction there is not a clean kS. */
    public FeedforwardFit(double minSpeed) {
        this.minSpeed = minSpeed;
    }

    /** Adds one test run. Acceleration comes from the slope of the smoothed velocity. */
    public void addRun(double[] seconds, double[] volts, double[] velocity) {
        int n = seconds.length;
        double[] smooth = new double[n];
        for (int i = 0; i < n; i++) {
            int from = Math.max(0, i - SMOOTHING_HALF_WINDOW);
            int to = Math.min(n - 1, i + SMOOTHING_HALF_WINDOW);
            for (int j = from; j <= to; j++) {
                smooth[i] += velocity[j] / (to - from + 1);
            }
        }
        for (int i = SMOOTHING_HALF_WINDOW + 1; i < n - SMOOTHING_HALF_WINDOW - 1; i++) {
            double dt = seconds[i + 1] - seconds[i - 1];
            if (dt > 0 && Math.abs(smooth[i]) >= minSpeed) {
                add(volts[i], smooth[i], (smooth[i + 1] - smooth[i - 1]) / dt);
            }
        }
    }

    public void add(double volts, double velocity, double accel) {
        double[] x = {Math.signum(velocity), velocity, accel};
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                xtx[r][c] += x[r] * x[c];
            }
            xty[r] += x[r] * volts;
        }
        sumVolts += volts;
        sumVoltsSquared += volts * volts;
        count++;
    }

    public int count() {
        return count;
    }

    /** Null when the samples cannot separate the three constants, for example with only one test run. */
    public Result solve() {
        double det = det(xtx[0], xtx[1], xtx[2]);
        double scale = xtx[0][0] * xtx[1][1] * xtx[2][2];
        if (count < 3 || Math.abs(det) <= 1e-9 * Math.abs(scale)) {
            return null;
        }
        double[] k = new double[3];
        double explained = 0;
        for (int c = 0; c < 3; c++) {
            double[][] m = {xtx[0].clone(), xtx[1].clone(), xtx[2].clone()};
            for (int r = 0; r < 3; r++) {
                m[r][c] = xty[r];
            }
            k[c] = det(m[0], m[1], m[2]) / det;
            explained += k[c] * xty[c];
        }
        double total = sumVoltsSquared - sumVolts * sumVolts / count;
        double rSquared = 1 - (sumVoltsSquared - explained) / total;
        return new Result(new DriveFeedforward(k[0], k[1], k[2]), rSquared);
    }

    private static double det(double[] a, double[] b, double[] c) {
        return a[0] * (b[1] * c[2] - b[2] * c[1])
                - a[1] * (b[0] * c[2] - b[2] * c[0])
                + a[2] * (b[0] * c[1] - b[1] * c[0]);
    }
}
