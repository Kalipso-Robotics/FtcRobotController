package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationFlow.Button;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationFlow.State;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationFlow.Task;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.Axis;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.PushResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.SpinResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.RawSensors.OctoImu;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.RawSensors.PodCounts;
import org.junit.Test;

/** Spec 006 T010: the task flow, driven with scripted buttons and synthetic samples. */
public class CalibrationFlowTest {

    static final double CPM = 20.0, S0 = 1.0204, TRACK = 152.59;
    static final long DT = 20_000_000L; // 20 ms

    final CalibrationFlow flow = new CalibrationFlow(CPM, CPM, CPM, S0, TRACK);
    long seq = 0, t = 0;
    int x, y, x2;
    double hdg;

    // ---------------------------------------------------------------- helpers

    void feed(boolean valid, double rate) {
        seq++;
        t += DT;
        flow.onSample(new PodCounts(seq, t, valid, x, y, x2), new OctoImu(seq, t, valid, hdg, rate), t);
    }

    void feed() { feed(true, 0); }

    void feedStill(double seconds) {
        for (int i = 0; i <= seconds * 1e9 / DT; i++) feed();
    }

    void press(Button... bs) { for (Button b : bs) flow.onButton(b); }

    void open(Task task) {
        assertEquals(State.MENU, flow.state());
        while (flow.selected() != task) press(Button.DOWN);
        press(Button.A);
    }

    /** Dial the distance screen to exactly `in` (multiple of 1/16) with at least one dpad press. */
    void dialTo(double in) {
        press(Button.UP, Button.DOWN);
        while (flow.distanceIn() < in - 0.5) press(Button.UP);
        while (flow.distanceIn() > in + 0.5) press(Button.DOWN);
        while (flow.distanceIn() < in - 1e-9) press(Button.RIGHT);
        while (flow.distanceIn() > in + 1e-9) press(Button.LEFT);
    }

    /** One push trial in an open push task (READY), ending on the distance screen. */
    void pushToDistanceScreen(int dx, int dy, int dx2) {
        feed();
        press(Button.A);
        x += dx; y += dy; x2 += dx2;
        feed();
        press(Button.B);
    }

    /** One spin trial in an open SPIN task (READY): settle, A, spin `turns` (signed) reporting `factor` x true, B. */
    void spinTrial(double turns, double factor) {
        feedStill(CalibrationMath.SETTLE_S + 0.1);
        press(Button.A);
        assertEquals(State.RUNNING, flow.state());
        double theta = 2 * Math.PI * turns, x0 = x, x20 = x2, h0 = hdg;
        int steps = (int) Math.ceil(Math.abs(theta) / 0.1);
        for (int i = 1; i <= steps; i++) {
            double a = theta * i / steps;
            x = (int) Math.round(x0 + TRACK / 2 * a * CPM);
            x2 = (int) Math.round(x20 - TRACK / 2 * a * CPM);
            hdg = wrap(h0 + a * factor);
            feed(true, 6.0);
        }
        press(Button.B);
    }

    static double wrap(double a) { return Math.atan2(Math.sin(a), Math.cos(a)); }

    // ---------------------------------------------------------------- User Story 1 scenarios

    @Test
    public void s1_aInReadyStartsAndRecordsNothing() {
        feed();
        open(Task.PUSH_X);
        assertEquals(State.READY, flow.state());
        press(Button.A);
        assertEquals(State.RUNNING, flow.state());
        assertEquals(0, flow.acceptedCount(Task.PUSH_X));
    }

    @Test
    public void s2_aInRunningOnlyRezeroes() {
        feed();
        open(Task.PUSH_X);
        press(Button.A);
        x += 500;
        feed();
        press(Button.A);
        assertEquals(State.RUNNING, flow.state());
        assertEquals(x, flow.baseline().x);
        assertEquals(0, flow.acceptedCount(Task.PUSH_X));
    }

    @Test
    public void s3_bInRunningPushAsksForDistance() {
        feed();
        open(Task.PUSH_X);
        pushToDistanceScreen(36600, 0, 36650);
        assertEquals(State.ENTER_DISTANCE, flow.state());
        assertFalse(flow.dialed());
        assertEquals(0, flow.acceptedCount(Task.PUSH_X));
    }

    @Test
    public void s4_aWithoutDialAcceptsNothing_evenWithLastTrialsDistance() {
        feed();
        open(Task.PUSH_X);
        pushToDistanceScreen(36600, 0, 36650);
        dialTo(72);
        press(Button.A); // first trial accepted
        assertEquals(1, flow.acceptedCount(Task.PUSH_X));
        press(Button.A); // RESULT -> READY
        pushToDistanceScreen(36600, 0, 36650);
        assertEquals(72.0, flow.distanceIn(), 0); // value persists ...
        press(Button.A); // ... but cannot be accepted without a dpad press on this trial
        assertEquals(State.ENTER_DISTANCE, flow.state());
        assertEquals(1, flow.acceptedCount(Task.PUSH_X));
        assertTrue(flow.message().contains("dial"));
    }

    @Test
    public void s5_dialedAcceptEvaluates() {
        feed();
        open(Task.PUSH_X);
        PodCounts base = flow.latest();
        pushToDistanceScreen(36600, 0, 36650);
        dialTo(72);
        press(Button.A);
        assertEquals(State.RESULT, flow.state());
        PushResult r = flow.lastPush();
        PushResult expected = CalibrationMath.evaluatePush(Axis.X, base, flow.latest(), 72 * 25.4, 0);
        assertTrue(r.accepted);
        assertEquals(expected.cpmX, r.cpmX, 0);
        assertEquals(expected.cpmX2, r.cpmX2, 0);
    }

    @Test
    public void s6_bOnDistanceDiscards() {
        feed();
        open(Task.PUSH_X);
        pushToDistanceScreen(36600, 0, 36650);
        dialTo(72);
        press(Button.B);
        assertEquals(State.READY, flow.state());
        assertEquals(0, flow.acceptedCount(Task.PUSH_X));
    }

    @Test
    public void s7_aOnResultGoesToReadyThenAStarts() {
        feed();
        open(Task.PUSH_X);
        pushToDistanceScreen(36600, 0, 36650);
        dialTo(72);
        press(Button.A);
        press(Button.A);
        assertEquals(State.READY, flow.state());
        press(Button.A);
        assertEquals(State.RUNNING, flow.state());
    }

    @Test
    public void s8_yUndoesOnlyLastAccepted() {
        feed();
        open(Task.PUSH_X);
        for (int i = 0; i < 2; i++) {
            pushToDistanceScreen(36600 + i, 0, 36650);
            dialTo(72);
            press(Button.A);
            if (i == 0) press(Button.A);
        }
        assertEquals(2, flow.acceptedCount(Task.PUSH_X));
        press(Button.Y);
        assertEquals(1, flow.acceptedCount(Task.PUSH_X));
        assertEquals(36600 / (72 * 25.4), flow.values("COUNTS_PER_MM_X")[0], 1e-12);
    }

    @Test
    public void yWithNoTrials_noChange() {
        feed();
        open(Task.PUSH_X);
        pushToDistanceScreen(-100, 0, -100); // backwards: rejected
        dialTo(72);
        press(Button.A);
        assertEquals(State.RESULT, flow.state());
        assertFalse(flow.lastPush().accepted);
        press(Button.Y);
        assertEquals(0, flow.acceptedCount(Task.PUSH_X));
        assertEquals(State.RESULT, flow.state());
    }

    @Test
    public void s9_bFromReadyOrResultGoesToMenuKeepingTrials() {
        feed();
        open(Task.PUSH_X);
        press(Button.B);
        assertEquals(State.MENU, flow.state());
        open(Task.PUSH_X);
        pushToDistanceScreen(36600, 0, 36650);
        dialTo(72);
        press(Button.A);
        press(Button.B);
        assertEquals(State.MENU, flow.state());
        assertEquals(1, flow.acceptedCount(Task.PUSH_X));
    }

    // ---------------------------------------------------------------- extra flow rules

    @Test
    public void aPressedTwentyTimesInReadyAndRunning_neverRecords() {
        feed();
        open(Task.PUSH_X);
        for (int i = 0; i < 20; i++) {
            x += 1000; x2 += 1000;
            feed();
            press(Button.A);
            assertEquals(State.RUNNING, flow.state());
        }
        assertEquals(0, flow.acceptedCount(Task.PUSH_X));
        assertEquals(0, flow.drainLog().size());
        assertEquals(x, flow.baseline().x);
    }

    @Test
    public void aTwiceFastOnDistanceScreen_withoutDial_acceptsNothing() {
        feed();
        open(Task.PUSH_X);
        pushToDistanceScreen(36600, 0, 36650);
        press(Button.A, Button.A);
        assertEquals(State.ENTER_DISTANCE, flow.state());
        assertEquals(0, flow.acceptedCount(Task.PUSH_X));
    }

    @Test
    public void distanceBelowMin_notAccepted() {
        feed();
        open(Task.PUSH_X);
        pushToDistanceScreen(24000, 0, 24000);
        dialTo(47);
        press(Button.A);
        assertEquals(State.ENTER_DISTANCE, flow.state());
        assertTrue(flow.message().contains("48"));
        dialTo(0);
        press(Button.DOWN, Button.LEFT);
        assertEquals(0.0, flow.distanceIn(), 0); // floor 0
    }

    @Test
    public void distanceSteps() {
        feed();
        open(Task.PUSH_X);
        pushToDistanceScreen(36600, 0, 36650);
        double d0 = flow.distanceIn();
        press(Button.UP, Button.RIGHT, Button.RIGHT);
        assertEquals(d0 + 1 + 2.0 / 16, flow.distanceIn(), 1e-12);
        assertTrue(flow.dialed());
    }

    @Test
    public void spinBlockedUntilSettle_andCountdownRestartsOnMotion() {
        feed();
        open(Task.SPIN);
        feedStill(5);
        press(Button.A);
        assertEquals(State.READY, flow.state());
        assertTrue(flow.message().contains("still"));
        feed(true, CalibrationMath.STILL_RAD_S * 2); // bumped
        feedStill(9.9);
        press(Button.A);
        assertEquals(State.READY, flow.state());
        assertTrue(flow.settleRemainingS() > 0);
        feedStill(0.2);
        press(Button.A);
        assertEquals(State.RUNNING, flow.state());
    }

    @Test
    public void noValidSample_aDoesNotStart() {
        open(Task.PUSH_X);
        press(Button.A);
        assertEquals(State.READY, flow.state());
        assertFalse(flow.message().isEmpty());
        feed(false, 0);
        press(Button.A);
        assertEquals(State.READY, flow.state());
    }

    @Test
    public void repeatedSeqIgnored_invalidCounted_mismatchedSkipped() {
        feed();
        open(Task.PUSH_X);
        press(Button.A);
        // repeated seq: ignored even though it carries a big heading change
        flow.onSample(new PodCounts(seq, t, true, x, y, x2), new OctoImu(seq, t, true, 1.0, 0), t);
        assertEquals(0.0, flow.tracker().maxDeviation(), 0);
        // invalid: counted, not used
        feed(false, 0);
        assertEquals(1, flow.invalidCount());
        // mismatched pair (pods from one tick, IMU from another): skipped, not counted
        flow.onSample(new PodCounts(seq + 1, t, true, x, y, x2), new OctoImu(seq + 2, t, true, 1.0, 0), t);
        assertEquals(1, flow.invalidCount());
        assertEquals(0.0, flow.tracker().maxDeviation(), 0);
    }

    @Test
    public void emptySentinelIgnored() {
        flow.onSample(PodCounts.EMPTY, OctoImu.EMPTY, 0);
        assertEquals(0, flow.invalidCount());
        assertFalse(flow.latestOk());
    }

    @Test
    public void invalidLatestSample_endsTrialAsInvalid() {
        feed();
        open(Task.PUSH_X);
        press(Button.A);
        x += 36600; x2 += 36650;
        feed(false, 0);
        press(Button.B);
        dialTo(72);
        press(Button.A);
        assertTrue(flow.lastPush().reasons.contains("invalid sample"));
    }

    @Test
    public void bInMenuIsNoop() {
        press(Button.B, Button.Y, Button.LEFT);
        assertEquals(State.MENU, flow.state());
        assertEquals(Task.SIGNS, flow.selected());
        press(Button.UP);
        assertEquals(Task.SUMMARY, flow.selected()); // wraps
    }

    @Test
    public void summaryOpensAndBReturns() {
        open(Task.SUMMARY);
        assertEquals(State.SUMMARY, flow.state());
        press(Button.A, Button.Y);
        assertEquals(State.SUMMARY, flow.state());
        press(Button.B);
        assertEquals(State.MENU, flow.state());
    }

    @Test
    public void pushTurnedDuringTrialIsRejectedThroughFlow() {
        feed();
        open(Task.PUSH_X);
        press(Button.A);
        hdg = Math.toRadians(3);
        x += 18000; x2 += 18000;
        feed();
        hdg = 0;
        x += 18600; x2 += 18650;
        feed();
        press(Button.B);
        dialTo(72);
        press(Button.A);
        assertTrue(flow.lastPush().reasons.contains("robot turned"));
    }

    @Test
    public void cleanSpinsThroughFlowMatchEvaluateSpin() {
        feed();
        open(Task.SPIN);
        feedStill(CalibrationMath.SETTLE_S + 0.1);
        PodCounts base = flow.latest();
        double h0 = hdg;
        spinTrialAfterSettle(10, 1.003);
        SpinResult r = flow.lastSpin();
        assertNotNull(r);
        assertTrue(r.reasons.toString(), r.accepted);
        HeadingTracker ref = new HeadingTracker();
        ref.reset(h0);
        double total = 2 * Math.PI * 10 * 1.003; // reported
        SpinResult expected = CalibrationMath.evaluateSpin(total, 0, base, flow.latest(), CPM, CPM, S0);
        assertEquals(expected.scalar, r.scalar, 1e-9);
        assertEquals(expected.trackMm, r.trackMm, 1e-9);
        assertEquals(10, r.n);
        assertEquals(State.RESULT, flow.state());
        assertEquals(1, flow.acceptedCount(Task.SPIN));
        assertEquals("OctoConfig", flow.trackCpmSource());
    }

    private void spinTrialAfterSettle(double turns, double factor) {
        press(Button.A);
        double theta = 2 * Math.PI * turns, x0 = x, x20 = x2, h0 = hdg;
        int steps = (int) Math.ceil(Math.abs(theta) / 0.1);
        for (int i = 1; i <= steps; i++) {
            double a = theta * i / steps;
            x = (int) Math.round(x0 + TRACK / 2 * a * CPM);
            x2 = (int) Math.round(x20 - TRACK / 2 * a * CPM);
            hdg = wrap(h0 + a * factor);
            feed(true, 6.0);
        }
        press(Button.B);
    }

    @Test
    public void spinWithDataGapRejectedThroughFlow() {
        feed();
        open(Task.SPIN);
        feedStill(CalibrationMath.SETTLE_S + 0.1);
        press(Button.A);
        hdg = wrap(2.0); // one 2 rad jump
        feed(true, 6.0);
        press(Button.B);
        assertTrue(flow.lastSpin().reasons.contains("data gap"));
    }

    @Test
    public void spinTrialRequiresSettleEveryTrial() {
        feed();
        open(Task.SPIN);
        spinTrial(10, 1.003);
        press(Button.A); // RESULT -> READY
        press(Button.A); // just spun: not still for 10 s
        assertEquals(State.READY, flow.state());
    }
}
