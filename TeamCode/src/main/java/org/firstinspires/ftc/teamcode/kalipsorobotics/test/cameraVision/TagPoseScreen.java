package org.firstinspires.ftc.teamcode.kalipsorobotics.test.cameraVision;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;

import java.util.Locale;

/** The pure bits of the LimelightTagPoseTest screen (pass/fail, sanity marks, % of range), kept apart so the laptop tests them. */
public final class TagPoseScreen {
    private TagPoseScreen() {}

    public static final double PASS_MM = 30;
    public static final double PASS_DEG = 2;

    /** PASS: vision is within 30 mm on both axes and 2 deg of odometry. */
    public static boolean pass(double dxMm, double dyMm, double dDeg) {
        return Math.abs(dxMm) <= PASS_MM && Math.abs(dyMm) <= PASS_MM && Math.abs(dDeg) <= PASS_DEG;
    }

    /** ✓ when value is within target ± tol (NaN = ✗). */
    public static String mark(double value, double target, double tol) {
        return Math.abs(value - target) <= tol ? "✓" : "✗";
    }

    /** ✓ when value is at most max (NaN = ✗). */
    public static String markMax(double value, double max) {
        return value <= max ? "✓" : "✗";
    }

    /**
     * Deltas as % of range: dX, dY = 100 * mm / range; dHeading = 100 * tan(dH), the sideways miss that heading error
     * gives at that range (1 deg ~ 1.7 %). Same unit for all three, so tags at different ranges compare.
     */
    public static String pctOfRange(double dxMm, double dyMm, double dhDeg, double rangeMm) {
        return String.format(Locale.US, "(%+.1f%%, %+.1f%%, %+.1f%%)",
                100 * dxMm / rangeMm, 100 * dyMm / rangeMm, 100 * Math.tan(Math.toRadians(dhDeg)));
    }

    /** A tag's robot pose minus odometry, as % of the camera-to-tag range (the log's errPct). Heading is wrapped. */
    public static String errPct(double robotX, double robotY, double robotRad, double odoX, double odoY, double odoRad, double rangeMm) {
        double dDeg = Math.toDegrees(MathFunctions.angleWrapRad(robotRad - odoRad));
        return pctOfRange(robotX - odoX, robotY - odoY, dDeg, rangeMm);
    }
}
