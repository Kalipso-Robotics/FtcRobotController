package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.filters;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

/** Spec 009: which heading the 2-of-3 vote picks. */
public class HeadingVoteTest {

    private static final long MS = 1_000_000L;
    private static final double DEG = Math.PI / 180;

    /** Drives a HeadingVote with cumulative headings, one sample every 10 ms. */
    private static final class Vote {
        final HeadingVote v =
                new HeadingVote(100 * MS, 1.5 * DEG, 0.15, 500 * MS);
        long t;
        double o, h, p;
        boolean frozenHub; // else the hub has a live gyro's noise

        char step(double dO, double dH, double dP, boolean hubOk) {
            t += 10 * MS;
            o += dO;
            h += dH;
            p += dP;
            double noise = frozenHub || t / (10 * MS) % 2 == 0 ? 0 : 1e-5;
            return v.choose(t, o, h + noise, hubOk, p);
        }

        char step(double dO, double dH, double dP) {
            return step(dO, dH, dP, true);
        }

        /** n still ticks, all valid. */
        void warm(int n) {
            for (int i = 0; i < n; i++) assertEquals('o', step(0, 0, 0));
        }
    }

    @Test
    public void vote_allAgree_octo() {
        Vote v = new Vote();
        v.warm(12);
        for (int i = 0; i < 20; i++) assertEquals('o', v.step(DEG, DEG, DEG));
    }

    @Test
    public void vote_octoJump_hubOnSameTick() {
        Vote v = new Vote();
        v.warm(12);
        assertEquals('h', v.step(20 * DEG, 0, 0));
    }

    @Test
    public void vote_hubJump_staysOcto() {
        Vote v = new Vote();
        v.warm(12);
        assertEquals('o', v.step(0, 20 * DEG, 0));
        for (int i = 0; i < 5; i++) assertEquals('o', v.step(0, 0, 0));
    }

    @Test
    public void vote_podSlip_gyrosAgree_staysOcto() {
        Vote v = new Vote();
        v.warm(12);
        assertEquals('o', v.step(0, 0, 15 * DEG));
    }

    @Test
    public void vote_noTwoAgree_staysOcto() {
        Vote v = new Vote();
        v.warm(12);
        assertEquals('o', v.step(20 * DEG, -20 * DEG, 0));
    }

    @Test
    public void vote_hubNotOk_octoVsPod() {
        Vote agree = new Vote();
        for (int i = 0; i < 12; i++) assertEquals('o', agree.step(DEG, 99, DEG, false));
        Vote disagree = new Vote();
        for (int i = 0; i < 12; i++) disagree.step(0, 0, 0, false);
        assertEquals('o', disagree.step(20 * DEG, 0, 0, false));
    }

    @Test
    public void vote_hubBadAnywhereInWindow_notEligible() {
        Vote v = new Vote();
        v.warm(12);
        v.step(0, 0, 0, false); // one bad hub tick, then valid again
        // Octo jumps; the hub would outvote it, but it has no say for a window.
        assertEquals('o', v.step(20 * DEG, 0, 0, true));
    }

    @Test
    public void vote_holdThenTrustedAgain() {
        Vote v = new Vote();
        v.warm(12);
        assertEquals('h', v.step(20 * DEG, 0, 0));
        // The jump stays in the window ~100 ms (flagged), then 500 ms hold after the last flag.
        int ticks = 0;
        while (v.step(0, 0, 0) == 'h') {
            ticks++;
            assertTrue("never trusted again", ticks < 100);
        }
        assertTrue("released too early: " + ticks, ticks >= 50);
        assertTrue("released too late: " + ticks, ticks <= 62);
    }

    @Test
    public void vote_fastSpin_steppedHub_neverFlagged() {
        for (double degPerS : new double[]{90, 300, 600}) {
            Vote v = new Vote();
            v.warm(12);
            double perTick = degPerS * DEG / 100; // 10 ms ticks
            double hubPending = 0;
            for (int i = 0; i < 200; i++) {
                hubPending += perTick;
                double dH = 0;
                // 90 deg/s: the hub steps every 3rd tick (30 ms); the absolute term covers that error.
                // Faster: the hub moves every tick (no step error), so this checks only that the
                // relative term covers the 3% pod scale gap at speed. The real hub step time is
                // unmeasured: see quickstart (robot) for the check against TOL_REL x WINDOW_MS.
                int every = degPerS <= 90 ? 3 : 1;
                if (i % every == every - 1) {
                    dH = hubPending;
                    hubPending = 0;
                }
                assertEquals("rate " + degPerS + " tick " + i, 'o', v.step(perTick, dH, perTick * 1.03));
            }
        }
    }

    /** As logged 2026-12-29: yaw jumps to garbage in a hit, freezes for 0.6 s, then no data. */
    @Test
    public void vote_hubDies_podsSlipInEveryPhase_alwaysOcto() {
        for (int slipAt = 0; slipAt < 100; slipAt++) {
            Vote v = new Vote();
            v.warm(12);
            v.frozenHub = true;
            for (int i = 0; i < 100; i++) {
                double slip = i >= slipAt && i < slipAt + 6 ? 2.5 * DEG : 0;
                double hub = i == 0 ? 179 * DEG : 0;
                assertEquals("slip at " + slipAt + " tick " + i, 'o', v.step(DEG, hub, DEG + slip, i < 33));
            }
        }
    }

    /** As logged 2026-12-29 00:49: a dead hub came back 5 times for 0.6 s, valid, with its old frozen value. */
    @Test
    public void vote_deadHubReturnsFrozen_podsStuck_staysOcto() {
        Vote v = new Vote();
        v.warm(12);
        v.frozenHub = true;
        for (int i = 0; i < 100; i++) assertEquals('o', v.step(DEG, 0, DEG, false));
        for (int i = 0; i < 28; i++) assertEquals("tick " + i, 'o', v.step(DEG, 0, 0));
    }

    @Test
    public void vote_hubDiesWhileUsed_backToOctoAtOnce() {
        Vote v = new Vote();
        v.warm(12);
        assertEquals('h', v.step(20 * DEG, 0, 0));
        assertEquals('o', v.step(0, 0, 0, false));
    }

    @Test
    public void vote_hubComesBack_canVoteAgain() {
        Vote v = new Vote();
        v.warm(12);
        for (int i = 0; i < 50; i++) assertEquals('o', v.step(DEG, 0, DEG, false));
        assertEquals('o', v.step(DEG, 51 * DEG, DEG)); // catches up in one step
        for (int i = 0; i < 12; i++) assertEquals('o', v.step(DEG, DEG, DEG));
        assertEquals('h', v.step(20 * DEG, 0, 0));
    }

    @Test
    public void vote_oneSample_neverFlags() {
        Vote v = new Vote();
        assertEquals('o', v.step(20 * DEG, 0, 0));
    }

    @Test
    public void vote_clear_resetsFlagsAndWindow() {
        Vote v = new Vote();
        v.warm(12);
        assertEquals('h', v.step(20 * DEG, 0, 0));
        v.v.clear();
        assertEquals('o', v.v.src());
        assertEquals('o', v.step(0, 0, 0)); // fresh window, no hold
        assertEquals('o', v.step(0, 0, 0));
    }
}
