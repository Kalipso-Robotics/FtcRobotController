package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.filters;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometryComparer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;

/**
 * Picks each loop's heading change so a gyro spike never reaches the robot's heading.
 *
 * <p>The pods are the judge: over one loop their error is tiny, so a gyro that is far from them has
 * spiked. The first sensor in range of the pods wins: OctoQuad gyro, hub IMU, then the pods
 * themselves. It picks one and never averages, because averaging lets part of a spike in.
 *
 * <p>In range means |sensor's turn - pod turn| <= k * sigma, with
 * sigma = sqrt(a^2 + (b * pod turn)^2 + (c * distance)^2).
 *
 * <p>A step is never dropped for being big: after a missed read one step holds the whole missed turn,
 * and the pods show the same turn. When the pods can't be read the gyro's step is used unchecked, and
 * the next good pod read judges the whole stretch and corrects it.
 *
 * <p>Not caught: a spike slower than the range per loop. windowGapRad shows those (logged, not acted on).
 *
 * <p>All headings are radians, clockwise positive. No hardware and no clock, so it runs in unit tests.
 * Pattern source: OdometryComparer.HeadingVote.
 */
public final class HeadingSelector {

    public enum Source {
        OCTO, HUB, POD,
        /** The OctoQuad's step, not judged: no pod read to judge it with. */
        UNCHECKED
    }

    /** Normal gap between a gyro and the pods. */
    public static final class Noise {
        /** One loop (rad), per rad turned, and rad per mm driven. */
        public final double a, b, c;

        public Noise(double a, double b, double c) {
            this.a = a;
            this.b = b;
            this.c = c;
        }

        public static Noise ofDegrees(double aDeg, double b, double cDegPerMm) {
            return new Noise(Math.toRadians(aDeg), b, Math.toRadians(cDegPerMm));
        }

        public double sigma(double podTurnRad, double distanceMm) {
            double turn = b * podTurnRad, drive = c * distanceMm;
            return Math.sqrt(a * a + turn * turn + drive * drive);
        }
    }

    public static final class Limits {
        public final double k;
        public final Noise octo, hub;
        public final boolean useHub;

        public Limits(double k, Noise octo, Noise hub, boolean useHub) {
            this.k = k;
            this.octo = octo;
            this.hub = hub;
            this.useHub = useHub;
        }
    }

    /** One loop's answer. */
    public static final class Pick {
        public final Source source;
        /** The heading change to use for this loop. */
        public final double dTheta;
        /** Pod turn, each gyro minus it, and the octo's allowed gap. NaN when not judged; hubGap also when unusable. */
        public final double podTurn, octoGap, hubGap, octoRange;
        /** Octo minus pods added up over the last WINDOW_MS. */
        public final double windowGapRad;
        /** The window total is out of range although every loop in it was in range: a slow spike. */
        public final boolean slowSpike;

        Pick(Source source, double dTheta, double podTurn, double octoGap, double hubGap, double octoRange,
             double windowGapRad, boolean slowSpike) {
            this.source = source;
            this.dTheta = dTheta;
            this.podTurn = podTurn;
            this.octoGap = octoGap;
            this.hubGap = hubGap;
            this.octoRange = octoRange;
            this.windowGapRad = windowGapRad;
            this.slowSpike = slowSpike;
        }

        /** The octo gyro was judged and failed. */
        public boolean octoOutOfRange() {
            return source == Source.HUB || source == Source.POD;
        }
    }

    public static final long WINDOW_MS = 100;
    private static final long WINDOW_NS = WINDOW_MS * 1_000_000L;
    private static final int SIZE = 64; // > 100 ms at 2 ms loops; if it wraps, the window is only shorter

    // Since the last judged loop: the octo's total, and how much heading was already given out.
    private double octoSum, given;
    private RawSensors.PodCounts podRef; // null until the first good pod read
    private boolean hubSeeded;
    private double hubRefYaw;

    // Window totals, one entry per judged loop.
    private final long[] t = new long[SIZE];
    private final double[] gapSum = new double[SIZE], turnSum = new double[SIZE], distSum = new double[SIZE];
    private final boolean[] bad = new boolean[SIZE];
    private int n, head;
    private double windowGap;

    public HeadingSelector() {
        reset();
    }

    /** Forget everything: the next loop is not judged. For a new OpMode, when the robot may have been carried. */
    public void reset() {
        octoSum = given = 0;
        podRef = null;
        hubSeeded = false;
        n = 0;
        head = 0;
        gapSum[0] = turnSum[0] = distSum[0] = 0;
    }

    /** Heading change shown by the pods between two reads. */
    public static double podTurn(RawSensors.PodCounts from, RawSensors.PodCounts to) {
        return Math.toRadians(OctoConfig.monitorHeadingDeg(to.x - from.x, to.x2 - from.x2));
    }

    /** Straight-line distance shown by the pods between two reads, mm. */
    public static double podDistance(RawSensors.PodCounts from, RawSensors.PodCounts to) {
        double right = (to.x - from.x) / (double) OctoConfig.COUNTS_PER_MM_X;
        double left = (to.x2 - from.x2) / (double) OctoConfig.COUNTS_PER_MM_X2;
        double side = (to.y - from.y) / (double) OctoConfig.COUNTS_PER_MM_Y;
        return Math.hypot((left + right) / 2, side);
    }

    /**
     * Once per good OctoQuad localizer read.
     *
     * @param octoStep the OctoQuad's heading change since the last call
     * @param pods     the pod counts of the same read
     * @param hub      this loop's hub read, or EMPTY
     */
    public Pick update(double octoStep, RawSensors.PodCounts pods, RawSensors.HubImu hub, Limits limits) {
        octoSum += octoStep;
        if (!pods.valid || podRef == null) {
            given += octoStep;
            if (pods.valid) startFrom(pods, hub);
            return new Pick(Source.UNCHECKED, octoStep, Double.NaN, Double.NaN, Double.NaN, Double.NaN,
                    Double.NaN, false);
        }

        double podTurn = podTurn(podRef, pods);
        double distance = podDistance(podRef, pods);

        double octoGap = MathFunctions.angleWrapRad(octoSum - podTurn);
        double octoRange = limits.k * limits.octo.sigma(podTurn, distance);
        boolean octoOk = Math.abs(octoGap) <= octoRange; // false for NaN

        double hubGap = Double.NaN;
        if (hubSeeded && hub.valid) { // good at both ends of the same stretch as the pods
            double hubTurn = MathFunctions.angleWrapRad(hubRefYaw - hub.yawRad) / OdometryComparer.HUB_IMU_HEADING_SCALAR;
            hubGap = MathFunctions.angleWrapRad(hubTurn - podTurn);
        }
        boolean hubOk = limits.useHub && Math.abs(hubGap) <= limits.k * limits.hub.sigma(podTurn, distance);

        Source source = octoOk ? Source.OCTO : hubOk ? Source.HUB : Source.POD;
        double turn = podTurn + (octoOk ? octoGap : hubOk ? hubGap : 0);
        double dTheta = turn - given;

        boolean slow = addToWindow(pods.tNanos, octoGap, podTurn, distance, !octoOk, limits);
        startFrom(pods, hub);
        return new Pick(source, dTheta, podTurn, octoGap, hubGap, octoRange, windowGap, slow);
    }

    private void startFrom(RawSensors.PodCounts pods, RawSensors.HubImu hub) {
        podRef = pods;
        octoSum = given = 0;
        hubSeeded = hub.valid;
        hubRefYaw = hub.yawRad;
    }

    private boolean addToWindow(long tNs, double gap, double turn, double distance, boolean outOfRange, Limits limits) {
        int prev = head;
        head = (head + 1) % SIZE;
        t[head] = tNs;
        gapSum[head] = gapSum[prev] + gap;
        turnSum[head] = turnSum[prev] + turn;
        distSum[head] = distSum[prev] + distance;
        bad[head] = outOfRange;
        if (n < SIZE - 1) n++;

        // The oldest loop still inside the window; the totals just before it are the baseline.
        int base = prev;
        boolean anyBad = false;
        for (int back = 0; back < n; back++) {
            int i = (head - back + SIZE) % SIZE;
            if (t[i] <= tNs - WINDOW_NS) break;
            anyBad |= bad[i];
            base = (i - 1 + SIZE) % SIZE;
        }
        windowGap = gapSum[head] - gapSum[base];
        double range = limits.k * limits.octo.sigma(turnSum[head] - turnSum[base], distSum[head] - distSum[base]);
        return !anyBad && Math.abs(windowGap) > range;
    }
}
