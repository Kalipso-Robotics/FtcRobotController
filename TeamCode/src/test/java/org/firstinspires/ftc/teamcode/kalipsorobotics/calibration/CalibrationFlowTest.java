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
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;

import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.FlipResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.OctoImu;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.OctoLocalizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.PodCounts;
import org.junit.Test;

/** Spec 006 T010: the task flow, driven with scripted buttons and synthetic samples. */
public class CalibrationFlowTest {

    static final double CPM = 20.0, S0 = 1.0204, TRACK = 152.59;
    static final long DT = 20_000_000L; // 20 ms

    // FLIP forward model (board frame), same rule as CalibrationFlipTest: board reports pod + offset
    static final double PX = 36.1, PY = -76.0, TCPX0 = -29.0, TCPY0 = 76.3;

    final CalibrationFlow flow = new CalibrationFlow(CPM, CPM, CPM, S0, TRACK, TCPX0, TCPY0);
    long seq = 0, t = 0;
    int x, y, x2, lx, ly;
    double hdg;
    boolean locValid = true;

    // ---------------------------------------------------------------- helpers

    void feed(boolean valid, double rate) {
        seq++;
        t += DT;
        flow.onSample(new PodCounts(seq, t, valid, x, y, x2), new OctoImu(seq, t, valid, hdg, rate),
                new OctoLocalizer(seq, t, valid && locValid, OctoQuad.LocalizerStatus.RUNNING, lx, ly, 0, 0), t);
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
        assertEquals(72.0, flow.distanceIn(), 0); // clean preset: 3 field tiles
        assertEquals(0, flow.acceptedCount(Task.PUSH_X));
    }

    @Test
    public void s4_aAcceptsCleanPreset_andPresetReturnsEveryTrial() {
        int c72 = (int) Math.round(72 * 25.4 * CPM);
        feed();
        open(Task.PUSH_X);
        pushToDistanceScreen(c72, 0, c72);
        press(Button.A); // preset 72 in accepted with no dpad press
        assertEquals(State.RESULT, flow.state());
        assertEquals(1, flow.acceptedCount(Task.PUSH_X));
        press(Button.A); // RESULT -> READY
        pushToDistanceScreen(c72 + 508, 0, c72 + 508); // overshot by 1 in
        press(Button.UP); // adjust to 73
        press(Button.A);
        assertEquals(2, flow.acceptedCount(Task.PUSH_X));
        assertEquals(73 * 25.4, flow.lastPush().distanceMm, 1e-9);
        press(Button.A);
        pushToDistanceScreen(c72, 0, c72);
        assertEquals(72.0, flow.distanceIn(), 0); // back to the clean preset, not 73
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
    public void aTwiceFastOnDistanceScreen_recordsOnlyOneTrial() {
        int c72 = (int) Math.round(72 * 25.4 * CPM);
        feed();
        open(Task.PUSH_X);
        pushToDistanceScreen(c72, 0, c72);
        press(Button.A, Button.A); // accept, then RESULT -> READY; never a second record
        assertEquals(State.READY, flow.state());
        assertEquals(1, flow.acceptedCount(Task.PUSH_X));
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

    // ---------------------------------------------------------------- FLIP (US7)

    /** Robot seated in the outline at heading theta; the board reports the point pod + current offset. */
    void seat(double theta) {
        hdg = wrap(theta);
        double tx = PX + TCPX0, ty = PY + TCPY0, c = Math.cos(theta), sn = Math.sin(theta);
        lx = (int) Math.round(500 + c * tx - sn * ty);
        ly = (int) Math.round(-200 + sn * tx + c * ty);
    }

    /** One flip trial from READY: seated at th0, A, turned to th0 + rot, B. */
    void flipTrial(double th0, double rot) {
        seat(th0);
        feed();
        press(Button.A);
        assertEquals(State.RUNNING, flow.state());
        seat(th0 + rot);
        feed();
        press(Button.B);
        assertEquals(State.RESULT, flow.state());
    }

    @Test
    public void flipRecordsBothOffsetsMatchingEvaluateFlip() {
        seat(0.4);
        feed();
        open(Task.FLIP);
        flipTrial(0.4, Math.PI);
        FlipResult r = flow.lastFlip();
        assertTrue(r.reasons.toString(), r.accepted);
        assertEquals(1, flow.acceptedCount(Task.FLIP));
        assertEquals(-PX, flow.values("TCP_OFFSET_MM_X")[0], 0.5);
        assertEquals(-PY, flow.values("TCP_OFFSET_MM_Y")[0], 0.5);
    }

    @Test
    public void flipNeedsValidBoardPosition() {
        locValid = false;
        feed();
        open(Task.FLIP);
        press(Button.A);
        assertEquals(State.READY, flow.state());
        assertTrue(flow.message(), flow.message().contains("board position"));
    }

    @Test
    public void notAFlipRejectedThroughFlow() {
        feed();
        open(Task.FLIP);
        flipTrial(0, Math.PI / 2);
        assertFalse(flow.lastFlip().accepted);
        assertTrue(flow.lastFlip().reasons.contains("not a 180 flip: re-seat"));
        assertEquals(0, flow.acceptedCount(Task.FLIP));
    }

    @Test
    public void threeFlips_changeVerdictAndPasteLine_undoRemovesLast() {
        feed();
        open(Task.FLIP);
        double[] starts = {0.0, 1.0, -2.0};
        for (int i = 0; i < 3; i++) {
            flipTrial(starts[i], i % 2 == 0 ? Math.PI : -Math.PI);
            press(Button.A); // RESULT -> READY
        }
        assertEquals(3, flow.acceptedCount(Task.FLIP));
        boolean found = false;
        for (CalibrationFlow.Measured m : flow.measured()) {
            if (m.name.equals("TCP_OFFSET_MM_X")) {
                assertEquals(CalibrationMath.Verdict.CHANGE, m.verdict); // -29.0 set, true -36.1
                found = true;
            }
        }
        assertTrue(found);
        String line = null;
        for (String l : flow.summaryLines("2026-12-19")) if (l.startsWith("TCP_OFFSET_MM_X = ")) line = l;
        assertNotNull(flow.summaryLines("2026-12-19").toString(), line);
        String v = line.substring("TCP_OFFSET_MM_X = ".length(), line.indexOf("f;"));
        assertEquals(-PX, Double.parseDouble(v), 0.5); // whole-mm board output: +-0.35 mm per flip
        assertEquals(1, v.length() - v.indexOf('.') - 1); // 1 decimal, like OctoConfig
        flipTrial(0, Math.PI);
        press(Button.Y);
        assertEquals(3, flow.acceptedCount(Task.FLIP));
    }

    @Test
    public void flipLogRowsMatchHeader() {
        feed();
        open(Task.FLIP);
        flipTrial(0, Math.PI);
        press(Button.Y); // undo row too
        int cols = CalibrationFlow.LOG_HEADER.split(",", -1).length;
        for (String r : flow.drainLog()) assertEquals(r, cols, r.split(",", -1).length);
    }

    @Test
    public void tcpYNoteShowsTrackHalfOnceSpinHasData() {
        feed();
        open(Task.SPIN);
        spinTrial(10, 1.003);
        assertEquals(1, flow.acceptedCount(Task.SPIN));
        press(Button.B); // RESULT -> MENU
        for (CalibrationFlow.Measured m : flow.measured()) {
            if (m.name.equals("TCP_OFFSET_MM_Y")) assertTrue(m.note, m.note.contains("track/2 = 76.3"));
        }
    }
}
