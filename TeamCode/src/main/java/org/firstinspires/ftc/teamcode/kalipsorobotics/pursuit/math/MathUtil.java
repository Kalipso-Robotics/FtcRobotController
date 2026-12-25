package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.math;

public final class MathUtil {
    private MathUtil() {}

    public static double nCr(int n, int r) {
        double num = 1;
        double denom = 1;
        for (int i = n; i > n - r; i--) num *= i;
        for (int i = 1; i <= r; i++) denom *= i;
        return num / denom;
    }

    public static double clamp(double value, double lower, double upper) {
        return Math.max(lower, Math.min(upper, value));
    }

    /** Linear interpolation from start to end, with t clamped to [0, 1]. */
    public static double lerp(double start, double end, double t) {
        return start + (end - start) * clamp(t, 0, 1);
    }

    /**
     * Inverse of {@link #lerp}: where value falls between start and end, clamped to [0, 1].
     * Returns 0 when start equals end.
     */
    public static double inverseLerp(double start, double end, double value) {
        double range = end - start;
        if (range == 0) return 0;
        return clamp((value - start) / range, 0, 1);
    }

    public static boolean epsilonEquals(double value, double expected, double epsilon) {
        return Math.abs(value - expected) <= epsilon;
    }

    /**
     * Wraps value into the half-open range [min, max), as when an angle passes all the way around.
     *
     * @throws IllegalArgumentException if max is not greater than min
     */
    public static double wrap(double value, double min, double max) {
        double range = max - min;
        if (!(range > 0)) throw new IllegalArgumentException("max must be greater than min");
        // Java's % keeps the sign of the dividend, so shift negatives up before the final %.
        double offset = ((value - min) % range + range) % range;
        double wrapped = min + offset;
        return wrapped < max ? wrapped : min; // adding min back can round up to exactly max
    }

    private static final double TAU = 2 * Math.PI;

    /** Wraps an angle in radians into [0, 2π). */
    public static double angleModulus(double radians) {
        return wrap(radians, 0, TAU);
    }

    /** Wraps an angle in radians into [-π, π). */
    public static double angleModulusSigned(double radians) {
        return wrap(radians, -Math.PI, Math.PI);
    }

    /**
     * Signed shortest rotation from {@code from} to {@code to}, in radians within [-π, π).
     * Positive means counter-clockwise.
     */
    public static double angleDifference(double from, double to) {
        return angleModulusSigned(to - from);
    }
}
