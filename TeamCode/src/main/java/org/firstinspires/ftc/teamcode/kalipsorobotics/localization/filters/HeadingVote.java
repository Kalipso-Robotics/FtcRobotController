package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.filters;

import com.acmerobotics.dashboard.config.Config;

/**
 * Picks which gyro to trust: the OctoQuad's, unless the hub IMU and the wheel pods outvote it.
 *
 * <p>Each tick, every source's change over the last window is compared pairwise. When exactly one pair
 * agrees, the third source is wrong: an outvoted gyro is distrusted for the hold time. With no majority
 * nobody is outvoted.
 *
 * <p>The hub has a say only while it is valid on every tick of the window, its reading changed in the window
 * (a dead one repeats one value and still calls it valid; a live one has noise) and it is not distrusted itself.
 * It dies often (docs/robot/hardware-faults.md); from then on this is the OctoQuad gyro alone. The pods only
 * vote, they are never the heading, because they slip. Pure: no SDK, no clock.
 */
@Config
public final class HeadingVote {

    // Tuned, not measured. Copied when a vote is built, so one run always uses one set of values.
    /** Heading changes are compared over this much history. */
    public static double WINDOW_MS = 100;
    /** Two sources agree when their window changes differ by <= TOL_ABS_DEG + TOL_REL x the larger
     *  change. TOL_REL must be >= hub step time / window: a stepped hub is off by up to rate x step. */
    public static double TOL_ABS_DEG = 1.5;
    public static double TOL_REL = 0.15;
    /** A gyro that agreed with nobody stays distrusted this long after the last such tick. */
    public static double HOLD_MS = 500;

    private static final int SIZE = 64; // > 100 ms at 2 ms ticks; a wrap only shortens the window
    private static final long NEVER = Long.MIN_VALUE;

    private final long windowNs, holdNs;
    private final double tolAbsRad, tolRel;
    private final long[] t = new long[SIZE];
    private final double[] o = new double[SIZE], h = new double[SIZE], p = new double[SIZE];
    private final boolean[] hubOk = new boolean[SIZE];
    private int n, head = -1;
    private long octoFlagNs, hubFlagNs;
    private char src;

    /** With the Dashboard values of this moment. */
    public HeadingVote() {
        this((long) (WINDOW_MS * 1e6), Math.toRadians(TOL_ABS_DEG), TOL_REL, (long) (HOLD_MS * 1e6));
    }

    HeadingVote(long windowNs, double tolAbsRad, double tolRel, long holdNs) {
        this.windowNs = windowNs;
        this.tolAbsRad = tolAbsRad;
        this.tolRel = tolRel;
        this.holdNs = holdNs;
        clear();
    }

    public void clear() {
        n = 0;
        head = -1;
        octoFlagNs = hubFlagNs = NEVER;
        src = 'o';
    }

    public char src() {
        return src;
    }

    /** Cumulative headings including this tick's change; returns 'o' or 'h'. */
    public char choose(long tNs, double cumOcto, double cumHub, boolean hubValid, double cumPod) {
        head = (head + 1) % SIZE;
        t[head] = tNs;
        o[head] = cumOcto;
        h[head] = cumHub;
        p[head] = cumPod;
        hubOk[head] = hubValid;
        if (n < SIZE) n++;

        int oldest = head;
        boolean hubAlive = hubValid, hubChanged = false;
        for (int k = 1; k < n; k++) {
            int i = (head - k + SIZE) % SIZE;
            if (t[i] < tNs - windowNs) break;
            oldest = i;
            hubAlive &= hubOk[i];
            hubChanged |= h[i] != cumHub;
        }
        hubAlive &= hubChanged;

        if (hubAlive && oldest != head) { // at least two samples from all three: vote
            double dO = o[head] - o[oldest], dH = h[head] - h[oldest], dP = p[head] - p[oldest];
            boolean oh = agree(dO, dH);
            boolean op = agree(dO, dP);
            boolean hp = agree(dH, dP);
            if (op && !oh && !hp) hubFlagNs = tNs;
            if (hp && !oh && !op && isTrusted(hubFlagNs, tNs)) octoFlagNs = tNs;
        }
        boolean useHub = !isTrusted(octoFlagNs, tNs) && hubAlive && isTrusted(hubFlagNs, tNs);
        src = useHub ? 'h' : 'o';
        return src;
    }

    private boolean isTrusted(long flagNs, long tNs) {
        return flagNs == NEVER || tNs - flagNs >= holdNs;
    }

    private boolean agree(double a, double b) {
        return Math.abs(a - b) <= tolAbsRad + tolRel * Math.max(Math.abs(a), Math.abs(b));
    }
}
