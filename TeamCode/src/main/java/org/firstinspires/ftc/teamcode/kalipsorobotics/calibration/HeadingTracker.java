package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;

/**
 * Spec 006: unwraps a heading stream (radians, wrapped to +-pi) into a signed total that counts
 * every turn. maxStep catches a missed wrap or data gap (spin gate), maxDeviation catches a
 * turning push (push gate).
 */
public final class HeadingTracker {
    private double prev;
    private double total;
    private double maxStep;
    private double maxDeviation;

    public void reset(double headingRad) {
        prev = headingRad;
        total = 0;
        maxStep = 0;
        maxDeviation = 0;
    }

    public void add(double headingRad) {
        double d = MathFunctions.angleWrapRad(headingRad - prev);
        prev = headingRad;
        total += d;
        maxStep = Math.max(maxStep, Math.abs(d));
        maxDeviation = Math.max(maxDeviation, Math.abs(total));
    }

    /** Signed radians since reset, CCW positive, counting every wrap. */
    public double total() { return total; }

    /** Largest absolute wrapped step between consecutive samples. */
    public double maxStep() { return maxStep; }

    /** Largest |unwrapped heading - baseline| seen since reset. */
    public double maxDeviation() { return maxDeviation; }
}
