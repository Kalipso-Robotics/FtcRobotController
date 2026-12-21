package org.firstinspires.ftc.teamcode.kalipsorobotics.test.navigation;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Vector;

import java.util.List;
import java.util.Locale;

/**
 * Grades one pure pursuit run from per-loop pose and speed samples: peak speed, overshoot, final error,
 * settle time and peak cross-track error. Pure math, no hardware, so it is desk-tested.
 * Pattern source: test/KfSweep.java (pure tuner math with a desk test) and the error tracking in
 * test/AdaptivePurePursuitTest.java. Used by PurePursuitBrakeTuner.
 *
 * The target is the last waypoint. Overshoot is measured along the last segment's direction, so a run that
 * stops short or comes in from the side reports 0.
 */
public class BrakeRunMetrics {

    /** Immutable result of one run. NaN settleTimeS means the robot never stayed settled to the last sample. */
    public static final class Result {
        public final double peakSpeedMmPerS;
        public final double overshootMm;
        public final double finalPositionErrorMm;
        public final double finalHeadingErrorDeg;
        public final double settleTimeS;
        public final double peakCrossTrackMm;
        public final int samples;

        Result(double peakSpeedMmPerS, double overshootMm, double finalPositionErrorMm, double finalHeadingErrorDeg,
               double settleTimeS, double peakCrossTrackMm, int samples) {
            this.peakSpeedMmPerS = peakSpeedMmPerS;
            this.overshootMm = overshootMm;
            this.finalPositionErrorMm = finalPositionErrorMm;
            this.finalHeadingErrorDeg = finalHeadingErrorDeg;
            this.settleTimeS = settleTimeS;
            this.peakCrossTrackMm = peakCrossTrackMm;
            this.samples = samples;
        }

        public static final String CSV_HEADER =
                "peak_speed_mm_s,overshoot_mm,final_err_mm,final_hdg_err_deg,settle_s,peak_cross_track_mm,samples";

        public String csv() {
            return String.format(Locale.US, "%.1f,%.1f,%.1f,%.2f,%.3f,%.1f,%d", peakSpeedMmPerS, overshootMm,
                    finalPositionErrorMm, finalHeadingErrorDeg, settleTimeS, peakCrossTrackMm, samples);
        }

        /** key=value pairs for KLog. */
        public String keyValues() {
            return String.format(Locale.US,
                    "peak_speed_mm_s=%.1f overshoot_mm=%.1f final_err_mm=%.1f final_hdg_err_deg=%.2f settle_s=%.3f "
                            + "peak_cross_track_mm=%.1f samples=%d",
                    peakSpeedMmPerS, overshootMm, finalPositionErrorMm, finalHeadingErrorDeg, settleTimeS,
                    peakCrossTrackMm, samples);
        }
    }

    private final List<Position> polyline;
    private final Position target;
    private final Vector approach;
    private final double positionToleranceMm;
    private final double speedToleranceMmPerS;

    private double firstT = Double.NaN;
    private double settleStartT = Double.NaN;
    private double peakSpeed = 0;
    private double overshoot = 0;
    private double peakCrossTrack = 0;
    private double lastDistance = 0;
    private double lastHeadingErrDeg = 0;
    private int samples = 0;

    /**
     * @param waypoints the planned route, start first, target last (at least 2 points, distinct ends); the target
     *                  heading is the last point's theta
     */
    public BrakeRunMetrics(List<Position> waypoints, double positionToleranceMm, double speedToleranceMmPerS) {
        if (waypoints.size() < 2) {
            throw new IllegalArgumentException("need at least a start and a target waypoint");
        }
        this.polyline = waypoints;
        this.target = waypoints.get(waypoints.size() - 1);
        Vector last = Vector.between(waypoints.get(waypoints.size() - 2), target);
        if (last.getLength() < 1e-9) {
            throw new IllegalArgumentException("last segment has zero length");
        }
        this.approach = last.normalize();
        this.positionToleranceMm = positionToleranceMm;
        this.speedToleranceMmPerS = speedToleranceMmPerS;
    }

    public void addSample(double tSeconds, double x, double y, double headingRad, double speedMmPerS) {
        Position p = new Position(x, y, headingRad);
        if (samples == 0) {
            firstT = tSeconds;
        }
        samples++;
        peakSpeed = Math.max(peakSpeed, speedMmPerS);
        overshoot = Math.max(overshoot, Vector.between(target, p).dot(approach));
        peakCrossTrack = Math.max(peakCrossTrack, crossTrack(p));
        lastDistance = p.distanceTo(target);
        lastHeadingErrDeg = Math.toDegrees(MathFunctions.angleWrapRad(headingRad - target.getTheta()));

        boolean inside = lastDistance <= positionToleranceMm && speedMmPerS <= speedToleranceMmPerS;
        if (!inside) {
            settleStartT = Double.NaN;
        } else if (Double.isNaN(settleStartT)) {
            settleStartT = tSeconds;
        }
    }

    public Result result() {
        double settle = Double.isNaN(settleStartT) ? Double.NaN : settleStartT - firstT;
        return new Result(peakSpeed, overshoot, lastDistance, lastHeadingErrDeg, settle, peakCrossTrack, samples);
    }

    private double crossTrack(Position p) {
        double best = Double.MAX_VALUE;
        for (int i = 0; i + 1 < polyline.size(); i++) {
            Position a = polyline.get(i);
            Position b = polyline.get(i + 1);
            Vector ab = Vector.between(a, b);
            double len2 = ab.dot(ab);
            double t = len2 < 1e-12 ? 0 : MathFunctions.clamp(Vector.between(a, p).dot(ab) / len2, 0, 1);
            double dx = p.getX() - (a.getX() + t * ab.getX());
            double dy = p.getY() - (a.getY() + t * ab.getY());
            best = Math.min(best, Math.hypot(dx, dy));
        }
        return best;
    }
}
