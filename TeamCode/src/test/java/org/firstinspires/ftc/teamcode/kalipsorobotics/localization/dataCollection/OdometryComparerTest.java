package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometryComparer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** Spec 008: OdometryComparer math (T002) and output rows (T004). No hardware, no file. */
public class OdometryComparerTest {

    private static final double SIGN = OctoConfig.MIRROR_BOARD_FRAME ? -1 : 1;
    private static final double T = OctoConfig.TRACK_WIDTH_MM;
    private static final double R_POD = -SIGN * OctoConfig.TCP_OFFSET_MM_Y; // right pod, right of TCP
    private static final double PERP_FWD = -OctoConfig.TCP_OFFSET_MM_X;     // perp pod, fwd of TCP

    private final List<String> lines = new ArrayList<>();
    private long seq;

    private OdometryComparer comparer(Position start) {
        return new OdometryComparer(start, lines);
    }

    /** Pod distances (mm, robot frame) -> one board sample of raw counts. */
    private RawSensors.PodCounts pods(boolean valid, double rightMM, double backMM, double leftMM) {
        return new RawSensors.PodCounts(++seq, seq * 10_000_000L, valid,
                (int) Math.round(rightMM * OctoConfig.COUNTS_PER_MM_X),
                (int) Math.round(SIGN * backMM * OctoConfig.COUNTS_PER_MM_Y),
                (int) Math.round(leftMM * OctoConfig.COUNTS_PER_MM_X2));
    }

    /** CW-positive robot heading -> raw board heading (board frame). */
    private RawSensors.OctoImu octo(double robotHeadingRad) {
        return new RawSensors.OctoImu(seq, seq * 10_000_000L, true, SIGN * robotHeadingRad, 0);
    }

    /** True CW-positive heading -> what the hub reports (CCW+, over-reads by 1.032). */
    private RawSensors.HubImu hub(double robotHeadingRad) {
        return RawSensors.HubImu.of(seq, seq * 10_000_000L,
                -robotHeadingRad * OdometryComparer.HUB_IMU_HEADING_SCALAR, 0);
    }

    private void tick(OdometryComparer c, double r, double b, double l, double heading) {
        RawSensors.PodCounts p = pods(true, r, b, l);
        c.update(p, octo(heading), hub(heading), 0, 0, new Position(0, 0, 0), 10, 2);
    }

    private static void assertPose(OdometryComparer.P p, double x, double y, double tol) {
        assertEquals("x", x, p.x, tol);
        assertEquals("y", y, p.y, tol);
    }

    // ---------------------------------------------------------------- T002: math core

    @Test
    public void straightPush_allTracksMoveForward_podHeadingStays() {
        OdometryComparer c = comparer(new Position(0, 0, 0));
        for (int i = 0; i <= 10; i++) tick(c, 100 * i, 0, 100 * i, 0);
        OdometryComparer.Snapshot s = c.getSnapshot();
        assertPose(s.wheel, 1000, 0, 0.1);
        assertPose(s.wheelHub, 1000, 0, 0.1);
        assertPose(s.wheelFused, 1000, 0, 0.1);
        assertEquals(0, s.headPod, 1e-3);
    }

    @Test
    public void straightPush_followsTheStartHeading() {
        OdometryComparer c = comparer(new Position(100, 200, Math.PI / 2));
        for (int i = 0; i <= 10; i++) tick(c, 100 * i, 0, 100 * i, 0);
        // CW-positive: +90 deg faces +y, so forward motion adds to y.
        assertPose(c.getSnapshot().wheelFused, 100, 1200, 0.1);
    }

    @Test
    public void pureSpinAboutTheTcp_turnsCw90_withoutTranslating() {
        OdometryComparer c = comparer(new Position(0, 0, 0));
        for (int i = 0; i <= 90; i++) {
            double th = Math.toRadians(i);
            tick(c, -R_POD * th, PERP_FWD * th, (T - R_POD) * th, th);
        }
        OdometryComparer.Snapshot s = c.getSnapshot();
        assertEquals(Math.PI / 2, s.headPod, 1e-3);
        assertEquals(Math.PI / 2, s.headOcto, 1e-9);
        assertEquals(Math.PI / 2, s.headHub, 1e-9);
        assertPose(s.wheel, 0, 0, 1);
        assertPose(s.wheelHub, 0, 0, 1);
        assertPose(s.wheelFused, 0, 0, 1);
    }

    @Test
    public void constantArc_matchesTheClosedFormCircle() {
        double radius = 1000;
        OdometryComparer c = comparer(new Position(0, 0, 0));
        for (int i = 0; i <= 90; i++) {
            double th = Math.toRadians(i);
            tick(c, (radius - R_POD) * th, PERP_FWD * th, (radius + T - R_POD) * th, th);
        }
        // CW arc: x = R sin(t), y = R (1 - cos(t)).
        OdometryComparer.Snapshot s = c.getSnapshot();
        assertPose(s.wheelFused, radius, radius, 1);
        assertPose(s.wheelHub, radius, radius, 1);
        assertPose(s.wheel, radius, radius, 2); // pod heading carries count rounding
    }

    @Test
    public void firstValidSample_onlySeeds_evenWithHugeCountRegisters() {
        Position start = new Position(10, 20, 0.3);
        OdometryComparer c = comparer(start);
        RawSensors.PodCounts big = new RawSensors.PodCounts(1, 1, true, 400_000, -300_000, 250_000);
        RawSensors.OctoImu o = new RawSensors.OctoImu(1, 1, true, 1.0, 0);
        RawSensors.HubImu h = RawSensors.HubImu.of(1, 1, 2.0, 0);
        c.update(big, o, h, 500, 600, start, 10, 2);
        c.update(big, o, h, 500, 600, start, 10, 2);
        OdometryComparer.Snapshot s = c.getSnapshot();
        for (OdometryComparer.P p : new OdometryComparer.P[]{s.board, s.wheel, s.wheelHub, s.wheelFused}) {
            assertEquals(10, p.x, 0);
            assertEquals(20, p.y, 0);
            assertEquals(0.3, p.th, 0);
        }
        assertEquals(0.3, s.headOcto, 0);
        assertEquals(0.3, s.headHub, 0);
        assertEquals(0.3, s.headPod, 0);
    }

    @Test
    public void invalidBoardSample_isSkipped_nextValidIntegratesFromLastValid() {
        OdometryComparer c = comparer(new Position(0, 0, 0));
        tick(c, 0, 0, 0, 0);
        c.update(pods(false, 500, 0, 500), octo(0), hub(0), 0, 0, new Position(0, 0, 0), 10, 2);
        assertPose(c.getSnapshot().wheel, 0, 0, 0);
        assertFalse(c.getSnapshot().boardValid);
        tick(c, 500, 0, 500, 0);
        assertPose(c.getSnapshot().wheel, 500, 0, 0.1);
    }

    @Test
    public void hubInvalidOrEmpty_holdsHubHeading_thenCatchesUp() {
        OdometryComparer c = comparer(new Position(0, 0, 0));
        tick(c, 0, 0, 0, 0);
        tick(c, 0, 0, 0, 0.1);
        assertEquals(0.1, c.getSnapshot().headHub, 1e-12);
        c.update(pods(true, 0, 0, 0), octo(0.2), RawSensors.HubImu.of(seq, 1, Double.NaN, 0),
                0, 0, new Position(0, 0, 0), 10, 2);
        assertEquals(0.1, c.getSnapshot().headHub, 1e-12);
        c.update(pods(true, 0, 0, 0), octo(0.2), RawSensors.HubImu.EMPTY, 0, 0, new Position(0, 0, 0), 10, 2);
        assertEquals(0.1, c.getSnapshot().headHub, 1e-12);
        assertFalse(c.getSnapshot().hubValid);
        tick(c, 0, 0, 0, 0.3);
        assertEquals(0.3, c.getSnapshot().headHub, 1e-12);
    }

    @Test
    public void signs_octoIsMirrored_hubIsNegatedAndScaled_podIsLeftMinusRight() {
        OdometryComparer c = comparer(new Position(0, 0, 0));
        c.update(pods(true, 0, 0, 0), new RawSensors.OctoImu(seq, 1, true, 0, 0),
                RawSensors.HubImu.of(seq, 1, 0, 0), 0, 0, new Position(0, 0, 0), 10, 2);
        c.update(pods(true, 0, 0, T * 0.01), new RawSensors.OctoImu(seq, 2, true, 0.2, 0),
                RawSensors.HubImu.of(seq, 2, 0.2, 0), 0, 0, new Position(0, 0, 0), 10, 2);
        OdometryComparer.Snapshot s = c.getSnapshot();
        assertEquals(SIGN * 0.2, s.headOcto, 1e-12);
        assertEquals(-0.2 / 1.032, s.headHub, 1e-12);
        assertEquals(0.01, s.headPod, 1e-3);
    }

    @Test
    public void hubYawCrossingPlusMinus180_doesNotJump() {
        OdometryComparer c = comparer(new Position(0, 0, 0));
        c.update(pods(true, 0, 0, 0), octo(0), RawSensors.HubImu.of(seq, 1, 3.1, 0),
                0, 0, new Position(0, 0, 0), 10, 2);
        c.update(pods(true, 0, 0, 0), octo(0), RawSensors.HubImu.of(seq, 2, -3.1, 0),
                0, 0, new Position(0, 0, 0), 10, 2);
        // raw (CW+) went -3.1 -> +3.1: a 0.083 rad step across the wrap, not 6.2.
        assertEquals((2 * Math.PI - 6.2) * -1 / 1.032, c.getSnapshot().headHub, 1e-9);
    }

    @Test
    public void boardPose_isStartPlusBoardMotion_rotatedIntoOurFrame() {
        Position start = new Position(10, 20, 0.3);
        OdometryComparer c = comparer(start);
        RawSensors.OctoImu o = new RawSensors.OctoImu(1, 1, true, 0.1, 0);
        c.update(pods(true, 0, 0, 0), o, RawSensors.HubImu.EMPTY, 50, 60, start, 10, 2);
        c.update(pods(true, 0, 0, 0), o, RawSensors.HubImu.EMPTY, 150, 60, start, 10, 2);
        double off = 0.3 - SIGN * 0.1;
        assertPose(c.getSnapshot().board, 10 + 100 * Math.cos(off), 20 + 100 * Math.sin(off), 1e-9);
    }

    /**
     * SC-005: frozen copy of CompareOdometryTest.LegacyOdometry.update (2026-12-20) with the
     * IMU-health fallback removed (usedWheel forced false). Track must agree with it to 1e-9.
     */
    private static final class FrozenLegacy {
        double x, y, thetaRad, prevRightMM, prevLeftMM, prevBackMM, prevImuHeadingRad;

        void update(double rightMM, double leftMM, double backMM, double imuHeadingRad) {
            double deltaRight = rightMM - prevRightMM;
            double deltaLeft = leftMM - prevLeftMM;
            double deltaBack = backMM - prevBackMM;
            prevRightMM = rightMM;
            prevLeftMM = leftMM;
            prevBackMM = backMM;
            double deltaTheta = MathFunctions.angleWrapRad(imuHeadingRad - prevImuHeadingRad);
            prevImuHeadingRad = imuHeadingRad;
            double track = OctoConfig.TRACK_WIDTH_MM;
            double rightPod = R_POD;
            double deltaX = ((track - rightPod) * deltaRight + rightPod * deltaLeft) / track;
            double deltaY = deltaBack - PERP_FWD * deltaTheta;
            double relX = deltaX, relY = deltaY;
            if (Math.abs(deltaTheta) >= 1e-4) {
                double forwardRadius = deltaX / deltaTheta;
                double strafeRadius = deltaY / deltaTheta;
                relX = forwardRadius * Math.sin(deltaTheta) - strafeRadius * (1 - Math.cos(deltaTheta));
                relY = strafeRadius * Math.sin(deltaTheta) + forwardRadius * (1 - Math.cos(deltaTheta));
            }
            double sinT = Math.sin(thetaRad);
            double cosT = Math.cos(thetaRad);
            x += relX * cosT - relY * sinT;
            y += relY * cosT + relX * sinT;
            thetaRad = MathFunctions.angleWrapRad(thetaRad + deltaTheta);
        }
    }

    @Test
    public void track_agreesWithLegacyOdometryMath_to1e9() {
        Random rnd = new Random(42);
        FrozenLegacy legacy = new FrozenLegacy();
        OdometryComparer.Track track = new OdometryComparer.Track();
        double r = 0, l = 0, b = 0, h = 0;
        for (int i = 0; i < 2000; i++) {
            double nr = r + rnd.nextDouble() * 10 - 5;
            double nl = l + rnd.nextDouble() * 10 - 5;
            double nb = b + rnd.nextDouble() * 6 - 3;
            double nh = h + rnd.nextDouble() * 0.04 - 0.02;
            legacy.update(nr, nl, nb, nh);
            track.step(nr - r, nl - l, nb - b, MathFunctions.angleWrapRad(nh - h));
            r = nr; l = nl; b = nb; h = nh;
        }
        assertEquals(legacy.x, track.x, 1e-9);
        assertEquals(legacy.y, track.y, 1e-9);
        assertEquals(legacy.thetaRad, MathFunctions.angleWrapRad(track.th), 1e-9);
    }

    // ---------------------------------------------------------------- T004: output rows

    private String lastLine() {
        return lines.get(lines.size() - 1);
    }

    @Test
    public void header_thenTickRows_withTheHeadersColumnCount() {
        OdometryComparer c = comparer(new Position(1, 2, 3));
        assertTrue(lines.get(0).startsWith("# OdoCompare v2"));
        assertTrue(lines.contains("# fuse window_ms=" + OdometryComparer.WINDOW_MS
                + " tol_abs_deg=" + OdometryComparer.TOL_ABS_DEG + " tol_rel=" + OdometryComparer.TOL_REL
                + " hold_ms=" + OdometryComparer.HOLD_MS));
        assertEquals(OdometryComparer.COLUMNS, lines.get(lines.size() - 1));
        tick(c, 0, 0, 0, 0);
        tick(c, 10, 0, 10, 0);
        String[] cols = lastLine().split(",", -1);
        assertEquals("T", cols[0]);
        assertEquals(OdometryComparer.COLUMNS.split(",").length, cols.length);
    }

    @Test
    public void matchPoseChanged_logsAnEvent_andLeavesTheEstimatorsAlone() {
        OdometryComparer c = comparer(new Position(0, 0, 0));
        tick(c, 0, 0, 0, 0);
        tick(c, 300, 0, 300, 0);
        c.matchPoseChanged(new Position(5, 6, 1));
        assertTrue(lastLine().startsWith("E,"));
        assertTrue(lastLine().contains(",match_reset,5.0,6.0,1.0"));
        tick(c, 300, 0, 300, 0);
        OdometryComparer.Snapshot s = c.getSnapshot();
        assertPose(s.wheel, 300, 0, 0.1);
        assertEquals(0, s.headOcto, 0);
    }

    @Test
    public void mark_errorsAreSnapshotMinusTruth_thetaWrapped() {
        OdometryComparer c = comparer(new Position(0, 0, 0));
        tick(c, 0, 0, 0, 0);
        tick(c, 1000, 0, 1000, 0);
        double[] e = c.mark("TRIAL", new Position(0, 0, 2 * Math.PI - 0.1));
        assertEquals(1000, e[OdometryComparer.E_WHEEL], 0.1);
        assertEquals(1000, e[OdometryComparer.E_WFUSED], 0.1);
        assertEquals(0.1, e[OdometryComparer.E_WFUSED + 2], 1e-9);
        assertEquals(0.1, e[OdometryComparer.E_HEAD], 1e-9);
        assertTrue(lastLine().startsWith("E,"));
        assertTrue(lastLine().contains(",TRIAL,"));
    }

    @Test
    public void reset_putsEverythingAtThePose_andReseeds() {
        OdometryComparer c = comparer(new Position(0, 0, 0));
        tick(c, 0, 0, 0, 0);
        tick(c, 1000, 0, 1000, 0);
        c.reset(new Position(7, 8, 0));
        assertTrue(lastLine().contains(",reset,"));
        tick(c, 1000, 0, 1000, 0); // re-seed: no motion
        tick(c, 1100, 0, 1100, 0);
        assertPose(c.getSnapshot().wheelFused, 107, 8, 0.1);
    }

    @Test
    public void samePose_within1e9() {
        assertTrue(OdometryComparer.samePose(new Position(1, 2, 3), new Position(1, 2, 3 + 1e-10)));
        assertFalse(OdometryComparer.samePose(new Position(1, 2, 3), new Position(1, 2.001, 3)));
    }

    // ---------------------------------------------------------------- spec 009: HeadingVote (T005)

    private static final long MS = 1_000_000L;
    private static final double DEG = Math.PI / 180;

    /** Drives a HeadingVote with cumulative headings, one sample every 10 ms. */
    private static final class Vote {
        final OdometryComparer.HeadingVote v =
                new OdometryComparer.HeadingVote(100 * MS, 1.5 * DEG, 0.15, 500 * MS);
        long t;
        double o, h, p;

        char step(double dO, double dH, double dP, boolean hubOk) {
            t += 10 * MS;
            o += dO;
            h += dH;
            p += dP;
            return v.choose(t, o, h, hubOk, p);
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
    public void vote_noTwoAgree_pod() {
        Vote v = new Vote();
        v.warm(12);
        assertEquals('p', v.step(20 * DEG, -20 * DEG, 0));
    }

    @Test
    public void vote_hubNotOk_octoVsPod() {
        Vote agree = new Vote();
        for (int i = 0; i < 12; i++) assertEquals('o', agree.step(DEG, 99, DEG, false));
        Vote disagree = new Vote();
        for (int i = 0; i < 12; i++) disagree.step(0, 0, 0, false);
        assertEquals('p', disagree.step(20 * DEG, 0, 0, false));
    }

    @Test
    public void vote_hubBadAnywhereInWindow_notEligible() {
        Vote v = new Vote();
        v.warm(12);
        v.step(0, 0, 0, false); // one bad hub tick, then valid again
        // Octo jumps; the hub would outvote it, but it is not eligible for a window, so pod wins.
        assertEquals('p', v.step(20 * DEG, 0, 0, true));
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

    // ---------------------------------------------------------------- spec 009: fused pose (T007)

    @Test
    public void fused_cleanArc_usesOcto_everyTick_andLogsTheSource() {
        double radius = 1000;
        OdometryComparer c = comparer(new Position(0, 0, 0));
        for (int i = 0; i <= 90; i++) {
            double th = Math.toRadians(i);
            tick(c, (radius - R_POD) * th, PERP_FWD * th, (radius + T - R_POD) * th, th);
            assertEquals("tick " + i, 'o', c.getSnapshot().fusedSrc);
            assertTrue(lastLine().endsWith(",o,10.0,2.0"));
        }
        OdometryComparer.Snapshot s = c.getSnapshot();
        assertPose(s.wheelFused, radius, radius, 1);
        assertEquals(s.wheelHub.th, s.wheelFused.th, 1e-6); // hub == octo here: same heading
        for (String l : lines) assertFalse(l, l.startsWith("E,") && l.contains(",fused_"));
    }

    @Test
    public void columns_haveFusedSourceAfterTheFusedPose() {
        assertTrue(OdometryComparer.COLUMNS.contains("wfused_x,wfused_y,wfused_th,fused_src,interval_ms"));
    }

    // ---------------------------------------------------------------- spec 009: rejection (T010)

    /** Robot still in x/y; each heading source set on its own (pod via (left - right) / track). */
    private void tick3(OdometryComparer c, double octoTh, double hubTh, double podTh) {
        c.update(pods(true, 0, 0, T * podTh), octo(octoTh), hub(hubTh), 0, 0, new Position(0, 0, 0), 10, 2);
    }

    private OdometryComparer warmed() {
        OdometryComparer c = comparer(new Position(0, 0, 0));
        for (int i = 0; i < 12; i++) tick3(c, 0, 0, 0);
        return c;
    }

    private int events(String kind) {
        int n = 0;
        for (String l : lines) if (l.startsWith("E,") && l.contains("," + kind + ",")) n++;
        return n;
    }

    @Test
    public void fused_octoJump_rejected_switchesToHub_SC001() {
        OdometryComparer c = warmed();
        tick3(c, Math.toRadians(20), 0, 0);
        OdometryComparer.Snapshot s = c.getSnapshot();
        assertEquals('h', s.fusedSrc);
        assertEquals(0, Math.toDegrees(s.wheelFused.th), 0.5);
        assertEquals(1, events("fused_h"));
    }

    @Test
    public void fused_hubJump_ignored_staysOcto() {
        OdometryComparer c = warmed();
        tick3(c, 0, Math.toRadians(20), 0);
        assertEquals('o', c.getSnapshot().fusedSrc);
        assertEquals(0, Math.toDegrees(c.getSnapshot().wheelFused.th), 0.5);
        assertEquals(0, events("fused_h") + events("fused_p") + events("fused_o"));
    }

    @Test
    public void fused_podSlip_gyrosAgree_ignored_SC002() {
        OdometryComparer c = warmed();
        tick3(c, 0, 0, Math.toRadians(15));
        OdometryComparer.Snapshot s = c.getSnapshot();
        assertEquals('o', s.fusedSrc);
        assertEquals(0, Math.toDegrees(s.wheelFused.th), 0.5);
        assertEquals(15, Math.toDegrees(s.wheel.th), 0.5); // the pod-only pose took the slip
    }

    @Test
    public void fused_recovers_afterHold_withOneEventEachWay() {
        OdometryComparer c = warmed();
        double jump = Math.toRadians(20);
        tick3(c, jump, 0, 0);
        for (int i = 0; i < 70; i++) tick3(c, jump, 0, 0); // octo holds its offset; changes agree again
        assertEquals('o', c.getSnapshot().fusedSrc);
        assertEquals(1, events("fused_h"));
        assertEquals(1, events("fused_o"));
        assertEquals(0, Math.toDegrees(c.getSnapshot().wheelFused.th), 0.5);
    }

    @Test
    public void fused_reset_thenImmediateJump_stillCaught() {
        OdometryComparer c = warmed();
        c.reset(new Position(0, 0, 0));
        tick3(c, 0, 0, 0); // re-seed
        tick3(c, 0, 0, 0);
        tick3(c, Math.toRadians(20), 0, 0);
        assertEquals('h', c.getSnapshot().fusedSrc);
        assertEquals(0, Math.toDegrees(c.getSnapshot().wheelFused.th), 0.5);
    }
}
