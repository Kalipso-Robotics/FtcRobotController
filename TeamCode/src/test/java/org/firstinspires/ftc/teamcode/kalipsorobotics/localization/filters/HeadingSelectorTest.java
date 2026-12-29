package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.filters;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometryComparer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.filters.HeadingSelector.Source;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** HeadingSelector: spikes, missed reads and dead sensors, on a robot turning at 200 deg/s. 10 ms loops. */
public class HeadingSelectorTest {

    private static final double TURN = 2.0; // deg per loop
    private static final HeadingSelector.Noise NOISE = HeadingSelector.Noise.ofDegrees(0.1, 0.01, 0.001);

    private final HeadingSelector selector = new HeadingSelector();
    private boolean useHub = false;
    private long seq;
    private double truth, octo, lastOcto, heading, podMm;
    private HeadingSelector.Pick pick;

    /** The robot turns by turnDeg while the OctoQuad adds errorDeg on top. */
    private void loop(double turnDeg, double errorDeg) {
        loop(turnDeg, errorDeg, true, true, truth + turnDeg);
    }

    private void loop(double turnDeg, double errorDeg, boolean podsOk, boolean hubOk, double hubDeg) {
        move(turnDeg, errorDeg);
        seq++;
        double sideMm = Math.toRadians(truth) * OctoConfig.TRACK_WIDTH_MM / 2;
        RawSensors.PodCounts pods = new RawSensors.PodCounts(seq, seq * 10_000_000L, podsOk,
                podsOk ? (int) Math.round((podMm - sideMm) * OctoConfig.COUNTS_PER_MM_X) : 0, 0,
                podsOk ? (int) Math.round((podMm + sideMm) * OctoConfig.COUNTS_PER_MM_X2) : 0);
        double yaw = hubOk ? -Math.toRadians(hubDeg) * OdometryComparer.HUB_IMU_HEADING_SCALAR : Double.NaN;
        pick = selector.update(Math.toRadians(octo - lastOcto), pods, RawSensors.HubImu.of(seq, seq * 10_000_000L, yaw, 0),
                new HeadingSelector.Limits(5, NOISE, NOISE, useHub));
        lastOcto = octo;
        heading += Math.toDegrees(pick.dTheta);
    }

    /** The robot moves, but nothing is read. */
    private void move(double turnDeg, double errorDeg) {
        truth += turnDeg;
        octo += turnDeg + errorDeg;
    }

    private void loops(int n) {
        for (int i = 0; i < n; i++) loop(TURN, 0);
    }

    @Test
    public void normalTurn_usesTheOctoQuadExactly() {
        for (int i = 0; i < 300; i++) {
            loop(TURN, 0.02);
            if (i > 0) assertEquals(Source.OCTO, pick.source);
        }
        assertEquals(octo, heading, 1e-6); // past 360 deg too
    }

    @Test
    public void spikeThatStays_isKeptOut() {
        loops(20);
        loop(TURN, 12);
        assertEquals(Source.POD, pick.source);
        loops(20);
        assertEquals(Source.OCTO, pick.source);
        assertEquals(truth, heading, 0.05);
    }

    @Test
    public void spikeThatReturns_isKeptOutBothWays() {
        loops(20);
        loop(TURN, 20);
        assertEquals(truth, heading, 0.05);
        loops(3);
        loop(TURN, -20);
        assertEquals(Source.POD, pick.source);
        loops(5);
        assertEquals(truth, heading, 0.08);
    }

    @Test
    public void spikeOver50Ms_isKeptOut() {
        loops(20);
        for (int i = 0; i < 5; i++) loop(TURN, 1.2);
        loops(20);
        assertEquals(truth, heading, 0.15);
    }

    @Test
    public void slowSpike_isMissedButReported() {
        loops(20);
        boolean reported = false;
        for (int i = 0; i < 10; i++) {
            loop(0, 0.3);
            assertEquals(Source.OCTO, pick.source);
            reported |= pick.slowSpike;
        }
        assertEquals(truth + 3, heading, 0.05);
        assertTrue(reported);
        loops(15);
        assertFalse(pick.slowSpike);
    }

    @Test
    public void caughtSpike_isNotAlsoReportedAsSlow() {
        loops(20);
        loop(TURN, 12);
        for (int i = 0; i < 15; i++) {
            assertFalse(pick.slowSpike);
            loop(TURN, 0);
        }
    }

    @Test
    public void realHit_isKept() {
        loops(20);
        loop(15, 0); // the robot really is knocked 15 deg in one loop: the pods show it too
        assertEquals(Source.OCTO, pick.source);
        assertEquals(truth, heading, 1e-6);
    }

    @Test
    public void missedReads_theNextStepHoldsTheWholeTurn() {
        loops(20);
        for (int i = 0; i < 120; i++) move(TURN, 0); // 240 deg unread
        octo -= 360; // the board's step comes wrapped
        loop(TURN, 0);
        assertEquals(Source.OCTO, pick.source);
        assertEquals(truth, heading, 1e-6);
    }

    @Test
    public void podsUnreadable_octoIsUsedThenJudged() {
        loops(20);
        loop(TURN, 0, false, true, truth + TURN);
        assertEquals(Source.UNCHECKED, pick.source);
        loop(TURN, 0);
        assertEquals(Source.OCTO, pick.source);
        assertEquals(truth, heading, 1e-6);
    }

    @Test
    public void spikeWhilePodsUnreadable_isTakenBackByTheNextGoodRead() {
        loops(20);
        loop(TURN, 12, false, true, truth + TURN);
        assertEquals(truth + 12, heading, 0.05);
        loop(TURN, 0);
        assertEquals(Source.POD, pick.source);
        assertEquals(truth, heading, 0.05);
    }

    @Test
    public void hubOn_isSecondChoice() {
        useHub = true;
        loops(20);
        loop(TURN, 12);
        assertEquals(Source.HUB, pick.source);
        assertEquals(truth, heading, 1e-6);
    }

    @Test
    public void hubOff_isNeverPicked() {
        loops(20);
        loop(TURN, 12);
        assertEquals(Source.POD, pick.source);
        assertEquals(0, Math.toDegrees(pick.hubGap), 0.05); // still computed, for the log
    }

    @Test
    public void deadHub_fallsThroughToThePods() {
        useHub = true;
        loops(20);
        loop(TURN, 12, true, false, 0); // no data
        assertEquals(Source.POD, pick.source);
        loop(TURN, 12, true, true, truth + TURN); // back, but its change covers no judged stretch yet
        assertEquals(Source.POD, pick.source);
        assertEquals(truth, heading, 0.08);
    }

    @Test
    public void frozenHub_isOutOfRange() {
        useHub = true;
        loops(20);
        double frozen = truth;
        loop(TURN, 0, true, true, frozen);
        loop(TURN, 12, true, true, frozen);
        assertEquals(Source.POD, pick.source);
    }

    @Test
    public void rangeGrowsWithTurnAndDistance() {
        assertEquals(Math.toRadians(0.1), NOISE.sigma(0, 0), 1e-12);
        assertEquals(Math.hypot(0.1, 1.8), Math.toDegrees(NOISE.sigma(Math.PI, 0)), 1e-9);
        assertEquals(Math.hypot(0.1, 1), Math.toDegrees(NOISE.sigma(0, 1000)), 1e-9);
    }

    @Test
    public void reset_doesNotJudgeTheRobotBeingCarried() {
        loops(20);
        selector.reset();
        loop(0, 40);
        assertEquals(Source.UNCHECKED, pick.source);
        loop(TURN, 0);
        assertEquals(Source.OCTO, pick.source);
    }

    /** A known limit: the pods are the judge, so a pod that stops counting overrules a good gyro. */
    @Test
    public void knownLimit_deadPodIsBelieved() {
        RawSensors.HubImu none = RawSensors.HubImu.EMPTY;
        HeadingSelector.Limits limits = new HeadingSelector.Limits(5, NOISE, NOISE, false);
        double given = 0;
        for (int i = 0; i <= 10; i++) { // straight at 1 m/s, left pod unplugged
            int right = (int) Math.round(10 * i * OctoConfig.COUNTS_PER_MM_X);
            pick = selector.update(0, new RawSensors.PodCounts(i + 1, i * 10_000_000L, true, right, 0, 0), none, limits);
            given += Math.toDegrees(pick.dTheta);
        }
        assertEquals(Source.POD, pick.source);
        assertEquals(-37.6, given, 0.2);
    }
}
