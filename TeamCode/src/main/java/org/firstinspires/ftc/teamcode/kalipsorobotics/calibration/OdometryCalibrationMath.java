package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometryComparer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.filters.HeadingSelector;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Every number OdometryCalibration works out: a, b, c for HeadingSelector, the calibration error, the
 * hub IMU's delay, and how many fake spikes the selector catches in a recording.
 *
 * <p>"Gap" is always gyro turn minus pod turn. Headings are radians, clockwise positive. No hardware.
 * Pattern source: CalibrationMath.
 */
public final class OdometryCalibrationMath {
    private OdometryCalibrationMath() {}

    /** a is never set below this. */
    public static final double MIN_A_RAD = Math.toRadians(0.1);
    /** MAD to standard deviation, for a bell curve. */
    private static final double MAD_TO_SIGMA = 1.4826;
    private static final int MIN_LOOPS = 20, MIN_MOVES = 4;
    /** The two b values should match within this factor. */
    private static final double MAX_B_RATIO = 2;

    public enum Step { PARKED, SLOW_TURN, FAST_TURN, STRAIGHT, MIXED }

    // ------------------------------------------------------------------------------ recording

    /** One good OctoQuad read, with the hub read that followed it. */
    public static final class Sample {
        public final RawSensors.PodCounts pods;
        public final RawSensors.HubImu hub;
        /** The OctoQuad's running heading total. */
        public final double octoHeading;

        public Sample(RawSensors.PodCounts pods, RawSensors.HubImu hub, double octoHeading) {
            this.pods = pods;
            this.hub = hub;
            this.octoHeading = octoHeading;
        }
    }

    /** One recorded stretch, standstill to standstill. */
    public static final class Move {
        public final Step step;
        public final List<Sample> samples;

        public Move(Step step, List<Sample> samples) {
            this.step = step;
            this.samples = samples;
        }

        private Sample first() { return samples.get(0); }
        private Sample last() { return samples.get(samples.size() - 1); }

        public double podTurn() { return HeadingSelector.podTurn(first().pods, last().pods); }

        public double distanceMm() { return HeadingSelector.podDistance(first().pods, last().pods); }

        /** Forward positive, mm. */
        public double forwardMm() {
            RawSensors.PodCounts p = first().pods, q = last().pods;
            return ((q.x - p.x) / (double) OctoConfig.COUNTS_PER_MM_X
                    + (q.x2 - p.x2) / (double) OctoConfig.COUNTS_PER_MM_X2) / 2;
        }

        /** NaN for the hub if any of its reads in the move failed. */
        public double gap(boolean hub) {
            double turn;
            if (hub) {
                turn = 0;
                for (int i = 1; i < samples.size(); i++) turn += hubStep(samples.get(i - 1), samples.get(i));
            } else {
                turn = last().octoHeading - first().octoHeading;
            }
            return turn - podTurn();
        }
    }

    /** Hub turn between two samples; NaN if either read failed. */
    static double hubStep(Sample from, Sample to) {
        if (!from.hub.valid || !to.hub.valid) return Double.NaN;
        return MathFunctions.angleWrapRad(from.hub.yawRad - to.hub.yawRad) / OdometryComparer.HUB_IMU_HEADING_SCALAR;
    }

    // ------------------------------------------------------------------------------ statistics

    /** Middle value; NaN when empty. */
    public static double median(double[] values) {
        if (values.length == 0) return Double.NaN;
        double[] v = values.clone();
        Arrays.sort(v);
        int mid = v.length / 2;
        return v.length % 2 == 1 ? v[mid] : (v[mid - 1] + v[mid]) / 2;
    }

    /** MAD spread around the middle value: ignores rare spikes. */
    public static double spread(double[] values) {
        double middle = median(values);
        double[] off = new double[values.length];
        for (int i = 0; i < off.length; i++) off[i] = Math.abs(values[i] - middle);
        return MAD_TO_SIGMA * median(off);
    }

    /**
     * MAD spread around zero, for whole moves. The selector tests the distance from zero, and left and
     * right turns put a calibration error on both sides of it, where "the middle value" means nothing.
     * The same as spread() once the calibration error is corrected.
     */
    public static double spreadAroundZero(double[] values) {
        double[] off = new double[values.length];
        for (int i = 0; i < off.length; i++) off[i] = Math.abs(values[i]);
        return MAD_TO_SIGMA * median(off);
    }

    /** Best-fit line through zero, y = slope * x. */
    public static final class Slope {
        public final double slope, stdError;

        Slope(double slope, double stdError) {
            this.slope = slope;
            this.stdError = stdError;
        }

        /** The slope is clearly not zero: a calibration error, not noise. */
        public boolean isReal() {
            return Math.abs(slope) > 3 * stdError;
        }
    }

    /** Least squares. NaN with fewer than MIN_MOVES points. */
    public static Slope fitSlope(double[] x, double[] y) {
        double xx = 0, xy = 0;
        for (int i = 0; i < x.length; i++) {
            xx += x[i] * x[i];
            xy += x[i] * y[i];
        }
        if (x.length < MIN_MOVES || xx == 0) return new Slope(Double.NaN, Double.NaN);
        double slope = xy / xx, left = 0;
        for (int i = 0; i < x.length; i++) left += MathFunctions.square(y[i] - slope * x[i]);
        return new Slope(slope, Math.sqrt(left / (x.length - 1) / xx));
    }

    // ------------------------------------------------------------------------------ a, b, c

    public static final class Fit {
        /** Ready for HeadingSelector. NaN values if there is not enough data. */
        public final HeadingSelector.Noise noise;
        public final double bSlow, bFast;
        /** Gap per rad turned and per mm driven forward: the calibration error. */
        public final Slope turnError, driveError;

        Fit(HeadingSelector.Noise noise, double bSlow, double bFast, Slope turnError, Slope driveError) {
            this.noise = noise;
            this.bSlow = bSlow;
            this.bFast = bFast;
            this.turnError = turnError;
            this.driveError = driveError;
        }

        public boolean isComplete() {
            return Double.isFinite(noise.a) && Double.isFinite(noise.b) && Double.isFinite(noise.c);
        }

        public boolean bValuesMatch() {
            return Math.max(bSlow, bFast) <= MAX_B_RATIO * Math.min(bSlow, bFast);
        }

        /** The track width that removes turnError. */
        public double correctedTrackWidthMm() {
            return OctoConfig.TRACK_WIDTH_MM / (1 + turnError.slope);
        }

        /** The left pod counts/mm that removes driveError (the right pod is kept). */
        public double correctedCountsPerMmX2() {
            return OctoConfig.COUNTS_PER_MM_X2 / (1 + driveError.slope * OctoConfig.TRACK_WIDTH_MM);
        }
    }

    /** a, b, c of the OctoQuad gyro, or of the hub IMU. The mixed drive is never used. */
    public static Fit fit(List<Move> moves, boolean hub) {
        double a = Double.NaN;
        for (Step step : new Step[]{Step.PARKED, Step.SLOW_TURN, Step.FAST_TURN, Step.STRAIGHT}) {
            double[] gaps = loopGaps(moves, step, hub);
            if (gaps.length < MIN_LOOPS) continue;
            double widest = Math.max(MIN_A_RAD, spread(gaps));
            a = Double.isNaN(a) ? widest : Math.max(a, widest);
        }
        double bSlow = perUnit(moves, Step.SLOW_TURN, hub, a);
        double bFast = perUnit(moves, Step.FAST_TURN, hub, a);
        double c = perUnit(moves, Step.STRAIGHT, hub, a);

        List<Move> turns = good(moves, Step.SLOW_TURN, hub);
        turns.addAll(good(moves, Step.FAST_TURN, hub));
        List<Move> straights = good(moves, Step.STRAIGHT, hub);
        double[] turnX = new double[turns.size()], driveX = new double[straights.size()];
        for (int i = 0; i < turnX.length; i++) turnX[i] = turns.get(i).podTurn();
        for (int i = 0; i < driveX.length; i++) driveX[i] = straights.get(i).forwardMm();

        return new Fit(new HeadingSelector.Noise(a, Math.max(bSlow, bFast), c), bSlow, bFast,
                fitSlope(turnX, moveGaps(turns, hub)), fitSlope(driveX, moveGaps(straights, hub)));
    }

    /** Single-loop gaps of a step. Loops with a missed sample in between are left out. */
    static double[] loopGaps(List<Move> moves, Step step, boolean hub) {
        List<Double> gaps = new ArrayList<>();
        for (Move m : moves) {
            if (m.step != step) continue;
            for (int i = 1; i < m.samples.size(); i++) {
                Sample from = m.samples.get(i - 1), to = m.samples.get(i);
                if (to.pods.seq != from.pods.seq + 1) continue;
                // The standstill before and after a move would make its noise look smaller than it is.
                boolean still = to.pods.x == from.pods.x && to.pods.x2 == from.pods.x2 && to.pods.y == from.pods.y;
                if (still && step != Step.PARKED) continue;
                double turn = hub ? hubStep(from, to) : to.octoHeading - from.octoHeading;
                double gap = turn - HeadingSelector.podTurn(from.pods, to.pods);
                if (Double.isFinite(gap)) gaps.add(gap);
            }
        }
        return toArray(gaps);
    }

    /** sqrt(spread^2 - a^2) / (turn or distance per move); 0 when the spread is below a. */
    private static double perUnit(List<Move> moves, Step step, boolean hub, double a) {
        List<Move> used = good(moves, step, hub);
        if (used.size() < MIN_MOVES) return Double.NaN;
        double[] size = new double[used.size()];
        for (int i = 0; i < size.length; i++) {
            size[i] = step == Step.STRAIGHT ? used.get(i).distanceMm() : Math.abs(used.get(i).podTurn());
        }
        double spread = spreadAroundZero(moveGaps(used, hub));
        return Math.sqrt(Math.max(0, spread * spread - a * a)) / median(size);
    }

    private static List<Move> good(List<Move> moves, Step step, boolean hub) {
        List<Move> out = new ArrayList<>();
        for (Move m : moves) {
            if (m.step == step && Double.isFinite(m.gap(hub))) out.add(m);
        }
        return out;
    }

    private static double[] moveGaps(List<Move> moves, boolean hub) {
        double[] out = new double[moves.size()];
        for (int i = 0; i < out.length; i++) out[i] = moves.get(i).gap(hub);
        return out;
    }

    // ------------------------------------------------------------------------------ hub delay

    private static final double MIN_LAG_MS = -20, MAX_LAG_MS = 150, LAG_STEP_MS = 1, RATE_HALF_MS = 10;

    /**
     * How late the hub's turn arrives compared to the OctoQuad's, ms: slide one turn rate over the
     * other until they match best. Middle value over the fast turns; NaN if no turn gives a clear answer.
     */
    public static double hubDelayMs(List<Move> moves) {
        List<Double> delays = new ArrayList<>();
        for (Move m : good(moves, Step.FAST_TURN, true)) {
            double d = hubDelayMs(m);
            if (Double.isFinite(d)) delays.add(d);
        }
        return median(toArray(delays));
    }

    private static double hubDelayMs(Move m) {
        int n = m.samples.size();
        double[] t = new double[n], octo = new double[n], hub = new double[n];
        for (int i = 0; i < n; i++) {
            Sample s = m.samples.get(i);
            t[i] = (s.pods.tNanos - m.first().pods.tNanos) / 1e6;
            octo[i] = s.octoHeading;
            hub[i] = i == 0 ? 0 : hub[i - 1] + hubStep(m.samples.get(i - 1), s);
        }
        double from = MAX_LAG_MS + RATE_HALF_MS, to = t[n - 1] + MIN_LAG_MS - RATE_HALF_MS;
        if (to - from < MAX_LAG_MS) return Double.NaN;

        double best = Double.NaN, bestMatch = 0.8; // below this the two curves don't look alike
        for (double lag = MIN_LAG_MS; lag <= MAX_LAG_MS; lag += LAG_STEP_MS) {
            double oo = 0, hh = 0, oh = 0, sumO = 0, sumH = 0;
            int count = 0;
            for (double at = from; at <= to; at += 5) {
                double o = change(t, octo, at - lag), h = change(t, hub, at);
                oo += o * o;
                hh += h * h;
                oh += o * h;
                sumO += o;
                sumH += h;
                count++;
            }
            double match = (oh - sumO * sumH / count)
                    / Math.sqrt((oo - sumO * sumO / count) * (hh - sumH * sumH / count));
            if (match > bestMatch) {
                bestMatch = match;
                best = lag;
            }
        }
        return best == MIN_LAG_MS || best == MAX_LAG_MS ? Double.NaN : best;
    }

    /** Turn in the RATE_HALF_MS on each side of a time. */
    private static double change(double[] t, double[] v, double at) {
        return valueAt(t, v, at + RATE_HALF_MS) - valueAt(t, v, at - RATE_HALF_MS);
    }

    private static double valueAt(double[] t, double[] v, double at) {
        int i = Arrays.binarySearch(t, at);
        if (i >= 0) return v[i];
        i = -i - 1;
        if (i == 0) return v[0];
        if (i == t.length) return v[t.length - 1];
        return v[i - 1] + (v[i] - v[i - 1]) * (at - t[i - 1]) / (t[i] - t[i - 1]);
    }

    // ------------------------------------------------------------------------------ testing the range

    /** The selector run over a recording, as it would have run on the robot. */
    public static final class Replay {
        /** Judged loops, and those where the OctoQuad gyro was out of range. */
        public int loops, outOfRange;
        /** The k that would have let every loop through. */
        public double largestK;
        /** Total heading change it gave. */
        public double heading;
    }

    public static Replay replay(List<Sample> samples, HeadingSelector.Limits limits) {
        return replay(samples, limits, 0, samples.size(), 0, 0, 0);
    }

    /** Replays samples [from, to). At spikeAt the OctoQuad starts to jump by spike, spread over spikeMs. */
    private static Replay replay(List<Sample> samples, HeadingSelector.Limits limits, int from, int to,
                                 int spikeAt, double spike, double spikeMs) {
        HeadingSelector selector = new HeadingSelector();
        Replay r = new Replay();
        double lastHeading = 0;
        for (int i = from; i < to; i++) {
            Sample s = samples.get(i);
            double heading = s.octoHeading;
            if (spike != 0 && i >= spikeAt) {
                double ms = (s.pods.tNanos - samples.get(spikeAt - 1).pods.tNanos) / 1e6;
                heading += spikeMs <= 0 ? spike : spike * Math.min(1, ms / spikeMs);
            }
            HeadingSelector.Pick p = selector.update(i == from ? 0 : heading - lastHeading, s.pods, s.hub, limits);
            lastHeading = heading;
            r.heading += p.dTheta;
            if (p.source == HeadingSelector.Source.UNCHECKED) continue;
            r.loops++;
            if (p.octoOutOfRange()) r.outOfRange++;
            r.largestK = Math.max(r.largestK, Math.abs(p.octoGap) * limits.k / p.octoRange);
        }
        return r;
    }

    public static final class SpikeTest {
        public final double spikeDeg, spreadMs;
        public final int tried, caught;
        /** Middle value of the heading error left behind. */
        public final double leftDeg;

        SpikeTest(double spikeDeg, double spreadMs, int tried, int caught, double leftDeg) {
            this.spikeDeg = spikeDeg;
            this.spreadMs = spreadMs;
            this.tried = tried;
            this.caught = caught;
            this.leftDeg = leftDeg;
        }
    }

    private static final int SPIKE_PLACES = 50, LOOPS_BEFORE = 5;

    /**
     * Adds a fake spike that stays at up to 50 places in the recording, one at a time. It counts as
     * caught when less than a quarter of it is left in the heading 200 ms after it ended.
     */
    public static SpikeTest testSpike(List<Sample> samples, HeadingSelector.Limits limits, double spikeDeg, double spreadMs) {
        List<Double> left = new ArrayList<>();
        int caught = 0;
        int stride = Math.max(1, samples.size() / SPIKE_PLACES);
        for (int at = LOOPS_BEFORE; at < samples.size(); at += stride) {
            long endNs = samples.get(at).pods.tNanos + (long) ((spreadMs + 200) * 1e6);
            int to = at;
            while (to < samples.size() && samples.get(to).pods.tNanos < endNs) to++;
            if (to == samples.size()) break;
            double clean = replay(samples, limits, at - LOOPS_BEFORE, to, 0, 0, 0).heading;
            double spiked = replay(samples, limits, at - LOOPS_BEFORE, to, at, Math.toRadians(spikeDeg), spreadMs).heading;
            double error = Math.toDegrees(Math.abs(spiked - clean));
            left.add(error);
            if (error < Math.abs(spikeDeg) / 4) caught++;
        }
        return new SpikeTest(spikeDeg, spreadMs, left.size(), caught, median(toArray(left)));
    }

    private static double[] toArray(List<Double> values) {
        double[] out = new double[values.size()];
        for (int i = 0; i < out.length; i++) out[i] = values.get(i);
        return out;
    }
}
