package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.OctoLocalizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.PodCounts;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Spec 006: every limit, statistic and verdict for CalibrateOdometryPods, in one place (FR-015).
 * Pure Java, no hardware types, so every precision rule is a desk test.
 */
public final class CalibrationMath {
    private CalibrationMath() {}

    // ---- limits (data-model.md "Limits")
    public static final double MIN_PUSH_IN = 48.0;
    public static final double MAX_PUSH_HEADING_DEG = 2.0;
    public static final double MAX_CROSS_AXIS_FRAC = 0.03;
    public static final double MAX_X_X2_PCT = 1.0;
    public static final double MAX_SPEC_PCT = 3.0;
    /** goBILDA 4-Bar pod: 2000 counts per rev on a 32 mm wheel. Sanity gate only, never a result. */
    public static final double SPEC_CPM = 2000.0 / (Math.PI * 32.0);
    public static final int MIN_TURNS = 5;
    public static final double MAX_TURN_FRAC = 0.1;
    public static final double MAX_STEP_RAD = Math.PI / 2;
    public static final double SCALAR_MIN = 0.9;
    public static final double SCALAR_MAX = 1.1;
    public static final double TRACK_MIN_MM = 100.0;
    public static final double TRACK_MAX_MM = 250.0;
    public static final double SETTLE_S = 10.0;
    public static final double STILL_RAD_S = 0.05;
    public static final double TARGET_CPM_PCT = 1.0;
    public static final double TARGET_SCALAR_PCT = 0.2;
    public static final double TARGET_TRACK_MM = 1.5;
    /** Looser than track: a TCP error never accumulates (the board just reports another point, <= 2|e|), and 3 hand flips spread ~1 mm. */
    public static final double TARGET_TCP_MM = 3.0;
    public static final double MAX_FLIP_ERR_DEG = 2.0;
    public static final double MAX_TCP_ERR_MM = 100.0;
    public static final int MIN_TRIALS = 3;

    public static final double MM_PER_IN = 25.4;

    // ---- statistics (research R6)

    /** Two-sided 95 % Student t, df 1..30. Beyond 30 the df-30 value is used (conservative). */
    private static final double[] T_975 = {
            12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228,
            2.201, 2.179, 2.160, 2.145, 2.131, 2.120, 2.110, 2.101, 2.093, 2.086,
            2.080, 2.074, 2.069, 2.064, 2.060, 2.056, 2.052, 2.048, 2.045, 2.042};

    public static double tValue(int df) {
        if (df < 1) return Double.POSITIVE_INFINITY;
        return T_975[Math.min(df, T_975.length) - 1];
    }

    public static final class Stats {
        public final int n;
        public final double mean;
        /** Sample standard deviation (n - 1); 0 when n < 2. */
        public final double std;
        /** 95 % confidence half-width t * s / sqrt(n); infinite when n < 2. */
        public final double halfWidth;

        Stats(int n, double mean, double std, double halfWidth) {
            this.n = n; this.mean = mean; this.std = std; this.halfWidth = halfWidth;
        }

        /** Half-width as a percentage of the mean. */
        public double halfWidthPct() { return 100.0 * halfWidth / Math.abs(mean); }
    }

    public static Stats stats(double[] v) {
        int n = v.length;
        if (n == 0) return new Stats(0, Double.NaN, 0, Double.POSITIVE_INFINITY);
        double sum = 0;
        for (double x : v) sum += x;
        double mean = sum / n;
        if (n < 2) return new Stats(n, mean, 0, Double.POSITIVE_INFINITY);
        double ss = 0;
        for (double x : v) ss += (x - mean) * (x - mean);
        double std = Math.sqrt(ss / (n - 1));
        return new Stats(n, mean, std, tValue(n - 1) * std / Math.sqrt(n));
    }

    // ---- push (research R1, R5; FR-008, FR-009)

    public enum Axis { X, Y }

    public static final class PushResult {
        public final Axis axis;
        public final boolean accepted;
        public final List<String> reasons;
        /** Counts per mm from this push; NaN for the pods this axis does not measure. */
        public final double cpmX, cpmX2, cpmY;
        public final double distanceMm;
        public final PodCounts start, end;

        PushResult(Axis axis, List<String> reasons, double cpmX, double cpmX2, double cpmY,
                   double distanceMm, PodCounts start, PodCounts end) {
            this.axis = axis; this.reasons = Collections.unmodifiableList(reasons);
            this.accepted = reasons.isEmpty();
            this.cpmX = cpmX; this.cpmX2 = cpmX2; this.cpmY = cpmY;
            this.distanceMm = distanceMm; this.start = start; this.end = end;
        }
    }

    /**
     * Counts per mm = count change / taped distance. Every failing gate is reported, not just the first.
     * maxHeadingDevRad is the largest heading excursion from the baseline seen during the push.
     */
    public static PushResult evaluatePush(Axis axis, PodCounts start, PodCounts end,
                                          double distanceMm, double maxHeadingDevRad) {
        List<String> reasons = new ArrayList<>();
        if (!start.valid || !end.valid) {
            reasons.add("invalid sample");
            return new PushResult(axis, reasons, Double.NaN, Double.NaN, Double.NaN, distanceMm, start, end);
        }
        double dx = end.x - start.x, dx2 = end.x2 - start.x2, dy = end.y - start.y;
        double cpmX = Double.NaN, cpmX2 = Double.NaN, cpmY = Double.NaN;
        double crossCounts;
        double[] measured;
        if (axis == Axis.X) {
            cpmX = dx / distanceMm;
            cpmX2 = dx2 / distanceMm;
            crossCounts = Math.abs(dy);
            measured = new double[] {cpmX, cpmX2};
        } else {
            cpmY = dy / distanceMm;
            crossCounts = Math.abs((dx + dx2) / 2);
            measured = new double[] {cpmY};
        }

        if (maxHeadingDevRad > Math.toRadians(MAX_PUSH_HEADING_DEG)) reasons.add("robot turned");
        if (crossCounts / SPEC_CPM > MAX_CROSS_AXIS_FRAC * distanceMm) reasons.add("push not straight");
        if (axis == Axis.X && pctApart(cpmX, cpmX2) > MAX_X_X2_PCT) reasons.add("pods disagree: twist or slip");
        boolean backwards = false, offSpec = false;
        for (double v : measured) {
            if (v <= 0) backwards = true;
            if (100.0 * Math.abs(v - SPEC_CPM) / SPEC_CPM > MAX_SPEC_PCT) offSpec = true;
        }
        if (backwards) reasons.add("pod counted backwards");
        if (offSpec) reasons.add("check pod or tape");
        return new PushResult(axis, reasons, cpmX, cpmX2, cpmY, distanceMm, start, end);
    }

    /** |a - b| as a percentage of their mean magnitude. */
    static double pctApart(double a, double b) {
        return 100.0 * Math.abs(a - b) / (Math.abs(a + b) / 2);
    }

    // ---- spin (research R2-R5; FR-011..FR-013)

    public static final class SpinResult {
        public final boolean accepted;
        public final List<String> reasons;
        /** Whole turns (true angle = 2 pi n). */
        public final int n;
        public final boolean ccw;
        public final double reportedRad, scalar, trackMm, mmX, mmX2;
        public final PodCounts start, end;

        SpinResult(List<String> reasons, int n, boolean ccw, double reportedRad, double scalar,
                   double trackMm, double mmX, double mmX2, PodCounts start, PodCounts end) {
            this.reasons = Collections.unmodifiableList(reasons); this.accepted = reasons.isEmpty();
            this.n = n; this.ccw = ccw; this.reportedRad = reportedRad; this.scalar = scalar;
            this.trackMm = trackMm; this.mmX = mmX; this.mmX2 = mmX2; this.start = start; this.end = end;
        }
    }

    /**
     * True angle from the whole turn count, IMU only for direction and fine count.
     * scalar = currentScalar * 2 pi N / |reported| (equal to the official form at board scalar 1.0, R2).
     * track = (mmX - mmX2) / (2 pi N dir): board frame x fwd / y left / CCW+, so a CCW spin rolls
     * the right pod X forward and the left pod X2 back (R4, same as OctoConfig.spinGeometry).
     */
    public static SpinResult evaluateSpin(double totalHeadingRad, double maxStepRad, PodCounts start, PodCounts end,
                                          double cpmX, double cpmX2, double currentScalar) {
        List<String> reasons = new ArrayList<>();
        boolean ccw = totalHeadingRad > 0;
        if (!start.valid || !end.valid) {
            reasons.add("invalid sample");
            return new SpinResult(reasons, 0, ccw, totalHeadingRad, Double.NaN, Double.NaN, Double.NaN, Double.NaN, start, end);
        }
        double mmX = (end.x - start.x) / cpmX, mmX2 = (end.x2 - start.x2) / cpmX2;
        double turns = Math.abs(totalHeadingRad) / (2 * Math.PI);
        int n = (int) Math.round(turns);
        if (n < MIN_TURNS) reasons.add("too few turns");
        if (maxStepRad > MAX_STEP_RAD) reasons.add("data gap");
        if (n == 0) {
            return new SpinResult(reasons, 0, ccw, totalHeadingRad, Double.NaN, Double.NaN, mmX, mmX2, start, end);
        }
        if (Math.abs(turns - n) > MAX_TURN_FRAC) reasons.add("not square to the wall");

        double trueRad = 2 * Math.PI * n;
        double scalar = currentScalar * trueRad / Math.abs(totalHeadingRad);
        if (scalar < SCALAR_MIN || scalar > SCALAR_MAX) reasons.add("scalar out of range");

        double dir = ccw ? 1 : -1;
        if (Math.signum(mmX) != dir || Math.signum(mmX2) != -dir) reasons.add("pods not opposite: check ports");
        double track = (mmX - mmX2) / (trueRad * dir);
        if (track < TRACK_MIN_MM || track > TRACK_MAX_MM) reasons.add("track width out of range");
        return new SpinResult(reasons, n, ccw, totalHeadingRad, scalar, track, mmX, mmX2, start, end);
    }

    // ---- verdict

    public enum Verdict { KEEP, CHANGE, MORE_TRIALS }

    /** Ready = n >= MIN_TRIALS and half-width within target (percent of mean, or absolute). */
    public static boolean ready(Stats s, double target, boolean targetIsPercent) {
        if (s.n < MIN_TRIALS) return false;
        return targetIsPercent ? s.halfWidthPct() <= target : s.halfWidth <= target;
    }

    /** KEEP when the current constant lies inside the 95 % interval (inclusive), CHANGE outside, MORE_TRIALS when not ready. */
    public static Verdict verdict(Stats s, double current, double target, boolean targetIsPercent) {
        return verdict(s, s.mean, current, target, targetIsPercent);
    }

    /** Same, centred on `value` instead of the mean (the scalar uses the mean of its two direction means). */
    public static Verdict verdict(Stats s, double value, double current, double target, boolean targetIsPercent) {
        if (!ready(s, target, targetIsPercent)) return Verdict.MORE_TRIALS;
        // 1e-9 relative slack: (mean + hw) - mean is not always exactly hw in floating point.
        return Math.abs(current - value) <= s.halfWidth * (1 + 1e-9) ? Verdict.KEEP : Verdict.CHANGE;
    }

    /** Track width of an evaluated spin re-computed with other counts per mm (FR-013 source switch). */
    public static double trackMm(SpinResult r, double cpmX, double cpmX2) {
        double mmX = (r.end.x - r.start.x) / cpmX, mmX2 = (r.end.x2 - r.start.x2) / cpmX2;
        return (mmX - mmX2) / (2 * Math.PI * r.n * (r.ccw ? 1 : -1));
    }

    // ---- flip (US7, FR-021/FR-022)

    public static final class FlipResult {
        public final boolean accepted;
        public final List<String> reasons;
        /** Reported rotation accumulated over the trial (not wrapped). */
        public final double rotationRad;
        /** Error of the reported point vs the footprint centre, board body frame, mm. */
        public final double ex, ey;
        /** Corrected offsets = current - error, board frame. */
        public final double tcpX, tcpY;
        public final OctoLocalizer start, end;

        FlipResult(List<String> reasons, double rotationRad, double ex, double ey, double tcpX, double tcpY,
                   OctoLocalizer start, OctoLocalizer end) {
            this.reasons = Collections.unmodifiableList(reasons); this.accepted = reasons.isEmpty();
            this.rotationRad = rotationRad; this.ex = ex; this.ey = ey; this.tcpX = tcpX; this.tcpY = tcpY;
            this.start = start; this.end = end;
        }
    }

    /**
     * The footprint centre C is the same at both seatings, and the board reports C + R(theta) e, where
     * e is its reported point's offset from C in the body frame (board frame: x fwd, y left, CCW+).
     * So dPos = (R(th1) - R(th0)) e, solved exactly (no 180-deg approximation). That matrix is
     * [[a, -b], [b, a]] with a = cos th1 - cos th0, b = sin th1 - sin th0. Path-independent: the board
     * integrates the whole turn, unlike pod counts. The board reports pod + offset (OctoConfig: offset =
     * -(pod position)), so moving the reported point by -e means offset - e.
     */
    public static FlipResult evaluateFlip(OctoLocalizer start, double th0, OctoLocalizer end, double th1,
                                          double totalRotationRad, double curTcpX, double curTcpY) {
        List<String> reasons = new ArrayList<>();
        if (start == null || end == null || !start.valid || !end.valid) {
            reasons.add("invalid sample");
            return new FlipResult(reasons, 0, Double.NaN, Double.NaN, Double.NaN, Double.NaN, start, end);
        }
        double rot = totalRotationRad; // accumulated, so 1.5 turns can't pass as a half turn
        if (Math.abs(Math.abs(rot) - Math.PI) > Math.toRadians(MAX_FLIP_ERR_DEG)) reasons.add("not a 180 flip: re-seat");
        double a = Math.cos(th1) - Math.cos(th0), b = Math.sin(th1) - Math.sin(th0);
        double dx = end.xMm - start.xMm, dy = end.yMm - start.yMm;
        double det = a * a + b * b; // about 4 near a flip
        double ex = (a * dx + b * dy) / det, ey = (-b * dx + a * dy) / det;
        if (Math.hypot(ex, ey) > MAX_TCP_ERR_MM) reasons.add("check outline or offsets");
        return new FlipResult(reasons, rot, ex, ey, curTcpX - ex, curTcpY - ey, start, end);
    }
}
