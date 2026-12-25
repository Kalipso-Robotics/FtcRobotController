package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

/**
 * Fits V = kS*sgn(v) + kV*v + kA*a to the system identification tests, in two parts solved
 * together. kS and kV fit the quasistatic (ramp) tests, after kA*a is taken off their volts:
 * a ramp still accelerates the robot, and left in, that acceleration reads as extra kS. kA fits
 * the dynamic (step) tests, after kS and kV are taken off theirs.
 *
 * Fitting all three together from all tests let the step tests' noisy speed readings at one
 * fixed voltage pull kV toward zero and push kS toward the step voltage.
 */
public final class FeedforwardFit {
    public static final class Result {
        public final double kS;
        public final double kV;
        public final double kA;
        /** How well a line in sgn(v) and v explains the quasistatic tests' volts. */
        public final double rSquared;

        Result(double kS, double kV, double kA, double rSquared) {
            this.kS = kS;
            this.kV = kV;
            this.kA = kA;
            this.rSquared = rSquared;
        }
    }

    private static final int SMOOTHING_HALF_WINDOW = 2;

    private final double minSpeed;

    // Quasistatic sums for the least squares of V on [sgn(v), v].
    private double sumSignSquared;
    private double sumSignSpeed;
    private double sumSpeedSquared;
    private double sumSignVolts;
    private double sumSpeedVolts;
    private double sumVolts;
    private double sumVoltsSquared;
    private double sumSignAccelQuasistatic;
    private double sumSpeedAccelQuasistatic;
    private int quasistaticCount;

    // Dynamic sums for the least squares of (V - kS*sgn(v) - kV*v) on a.
    private double sumVoltsAccel;
    private double sumSignAccel;
    private double sumSpeedAccel;
    private double sumAccelSquared;
    private int dynamicCount;

    /** Samples of a run slower than minSpeed are dropped, because static friction there is not a clean kS. */
    public FeedforwardFit(double minSpeed) {
        this.minSpeed = minSpeed;
    }

    /** Adds a slow voltage ramp. Its samples set kS and kV. */
    public void addQuasistaticRun(double[] seconds, double[] volts, double[] velocity) {
        addRun(seconds, volts, velocity, true);
    }

    /** Adds a voltage step. Its samples set kA. */
    public void addDynamicRun(double[] seconds, double[] volts, double[] velocity) {
        addRun(seconds, volts, velocity, false);
    }

    /**
     * Acceleration comes from the slope of the smoothed velocity.
     *
     * A sample that repeats the previous velocity reading is dropped: the loop read odometry
     * again before it updated. Keeping those would let a fast loop outweigh a slow one, and
     * would difference identical readings into zero acceleration.
     */
    private void addRun(double[] seconds, double[] volts, double[] velocity, boolean quasistatic) {
        int n = 0;
        double[] t = new double[seconds.length];
        double[] u = new double[seconds.length];
        double[] v = new double[seconds.length];
        for (int i = 0; i < seconds.length; i++) {
            if (n > 0 && velocity[i] == v[n - 1]) {
                continue;
            }
            t[n] = seconds[i];
            u[n] = volts[i];
            v[n] = velocity[i];
            n++;
        }

        double[] smooth = new double[n];
        for (int i = 0; i < n; i++) {
            int from = Math.max(0, i - SMOOTHING_HALF_WINDOW);
            int to = Math.min(n - 1, i + SMOOTHING_HALF_WINDOW);
            for (int j = from; j <= to; j++) {
                smooth[i] += v[j] / (to - from + 1);
            }
        }
        for (int i = SMOOTHING_HALF_WINDOW + 1; i < n - SMOOTHING_HALF_WINDOW - 1; i++) {
            double dt = t[i + 1] - t[i - 1];
            if (dt <= 0 || Math.abs(smooth[i]) < minSpeed) {
                continue;
            }
            double accel = (smooth[i + 1] - smooth[i - 1]) / dt;
            if (quasistatic) {
                addQuasistatic(u[i], smooth[i], accel);
            } else {
                addDynamic(u[i], smooth[i], accel);
            }
        }
    }

    public void addQuasistatic(double volts, double velocity, double accel) {
        double sign = Math.signum(velocity);
        sumSignAccelQuasistatic += sign * accel;
        sumSpeedAccelQuasistatic += velocity * accel;
        sumSignSquared += sign * sign;
        sumSignSpeed += sign * velocity;
        sumSpeedSquared += velocity * velocity;
        sumSignVolts += sign * volts;
        sumSpeedVolts += velocity * volts;
        sumVolts += volts;
        sumVoltsSquared += volts * volts;
        quasistaticCount++;
    }

    public void addDynamic(double volts, double velocity, double accel) {
        sumVoltsAccel += volts * accel;
        sumSignAccel += Math.signum(velocity) * accel;
        sumSpeedAccel += velocity * accel;
        sumAccelSquared += accel * accel;
        dynamicCount++;
    }

    public int count() {
        return quasistaticCount + dynamicCount;
    }

    /** Null when the samples cannot set all three constants, for example with no step test. */
    public Result solve() {
        double det = sumSignSquared * sumSpeedSquared - sumSignSpeed * sumSignSpeed;
        if (quasistaticCount < 3 || dynamicCount < 1 || sumAccelSquared <= 0
                || Math.abs(det) <= 1e-9 * sumSignSquared * sumSpeedSquared) {
            return null;
        }
        // kS and kV are linear in kA: kS = kS0 - kA*kSPerKA, and the same for kV.
        double kS0 = (sumSignVolts * sumSpeedSquared - sumSignSpeed * sumSpeedVolts) / det;
        double kV0 = (sumSignSquared * sumSpeedVolts - sumSignSpeed * sumSignVolts) / det;
        double kSPerKA = (sumSignAccelQuasistatic * sumSpeedSquared - sumSignSpeed * sumSpeedAccelQuasistatic) / det;
        double kVPerKA = (sumSignSquared * sumSpeedAccelQuasistatic - sumSignSpeed * sumSignAccelQuasistatic) / det;
        // Put them into the dynamic tests' least squares for kA and solve for kA.
        double denominator = sumAccelSquared - kSPerKA * sumSignAccel - kVPerKA * sumSpeedAccel;
        if (denominator <= 0) {
            return null;
        }
        double kA = (sumVoltsAccel - kS0 * sumSignAccel - kV0 * sumSpeedAccel) / denominator;
        double kS = kS0 - kA * kSPerKA;
        double kV = kV0 - kA * kVPerKA;

        // R^2 of kS and kV alone on the ramp volts.
        double explained = kS0 * sumSignVolts + kV0 * sumSpeedVolts;
        double total = sumVoltsSquared - sumVolts * sumVolts / quasistaticCount;
        double rSquared = 1 - (sumVoltsSquared - explained) / total;
        return new Result(kS, kV, kA, rSquared);
    }
}
