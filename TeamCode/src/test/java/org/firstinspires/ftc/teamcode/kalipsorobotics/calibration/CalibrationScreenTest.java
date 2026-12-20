package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationFlow.Button;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationFlow.State;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationFlow.Task;
import org.junit.Test;

import java.util.EnumSet;
import java.util.List;

/** Spec 006 T012/T016: screen text, gamepad drawing, summary. */
public class CalibrationScreenTest extends CalibrationFlowTest {

    String screen() { return String.join("\n", CalibrationScreen.render(flow)); }

    /** The three drawing lines (just above the legend). */
    String drawing() {
        List<String> l = CalibrationScreen.render(flow);
        return String.join("\n", l.subList(l.size() - 4, l.size() - 1));
    }

    static void assertLabels(String drawing, String present, String absent) {
        for (char c : present.toCharArray()) assertTrue("missing " + c + " in\n" + drawing, drawing.indexOf(c) >= 0);
        for (char c : absent.toCharArray()) assertFalse("unexpected " + c + " in\n" + drawing, drawing.indexOf(c) >= 0);
    }

    @Test
    public void activeButtonsFollowTransitions() {
        assertEquals(EnumSet.of(Button.UP, Button.DOWN, Button.A), CalibrationScreen.activeButtons(State.MENU));
        assertEquals(EnumSet.of(Button.A, Button.B), CalibrationScreen.activeButtons(State.READY));
        assertEquals(EnumSet.of(Button.A, Button.B), CalibrationScreen.activeButtons(State.RUNNING));
        assertEquals(EnumSet.of(Button.UP, Button.DOWN, Button.LEFT, Button.RIGHT, Button.A, Button.B),
                CalibrationScreen.activeButtons(State.ENTER_DISTANCE));
        assertEquals(EnumSet.of(Button.A, Button.B, Button.Y), CalibrationScreen.activeButtons(State.RESULT));
        assertEquals(EnumSet.of(Button.B), CalibrationScreen.activeButtons(State.SUMMARY));
    }

    @Test
    public void menuScreen() {
        String s = screen();
        for (Task t : Task.values()) assertTrue(s.contains(t.label));
        assertTrue(s.contains("> SIGNS"));
        assertLabels(drawing(), "^vA", "BY<>");
    }

    @Test
    public void readyScreenShowsProcedure() {
        feed();
        open(Task.PUSH_X);
        String s = screen();
        assertTrue(s.contains("Push straight FORWARD along wall"));
        assertTrue(s.contains("exactly 72 in"));
        assertLabels(drawing(), "AB", "^v<>Y");
    }

    @Test
    public void runningScreenShowsLiveValues() {
        feed();
        open(Task.PUSH_X);
        press(Button.A);
        x += 1234;
        feed();
        String s = screen();
        assertTrue(s, s.contains("X     1234"));
        assertTrue(s.contains("turned"));
        assertTrue(s.contains("cross-axis"));
        assertLabels(drawing(), "AB", "^v<>Y");
    }

    @Test
    public void distanceScreen() {
        feed();
        open(Task.PUSH_X);
        pushToDistanceScreen(36600, 0, 36650);
        assertTrue(screen().contains("72 in"));
        assertTrue(screen().contains("preset (3 tiles): A accepts"));
        press(Button.RIGHT, Button.RIGHT, Button.RIGHT);
        String s = screen();
        assertTrue(s, s.contains("72 3/16 in"));
        assertTrue(s.contains("adjusted: A accepts"));
        assertLabels(drawing(), "^v<>AB", "Y");
    }

    @Test
    public void resultScreenShowsReasonsAndStats() {
        feed();
        open(Task.PUSH_X);
        pushToDistanceScreen(36600, 0, 37003);
        dialTo(72);
        press(Button.A);
        String s = screen();
        assertTrue(s.contains("REJECTED"));
        assertTrue(s.contains("pods disagree: twist or slip"));
        assertTrue(s.contains("COUNTS_PER_MM_X: MORE_TRIALS"));
        assertLabels(drawing(), "ABY", "^v<>");
    }

    @Test
    public void spinReadyShowsSettleCountdown() {
        feed();
        open(Task.SPIN);
        assertTrue(screen().contains("settle: keep still"));
        feedStill(CalibrationMath.SETTLE_S + 0.1);
        assertTrue(screen().contains("settle: done"));
    }

    @Test
    public void inchesFormat() {
        assertEquals("72", CalibrationScreen.inches(72));
        assertEquals("72 3/16", CalibrationScreen.inches(72.1875));
        assertEquals("48 1/2", CalibrationScreen.inches(48.5));
    }

    // ---------------------------------------------------------------- signs (T015)

    @Test
    public void signsThroughFlowAndMenuWarning() {
        feed();
        open(Task.SIGNS);
        press(Button.A);
        x -= (int) (120 * CalibrationMath.SPEC_CPM); // X reversed
        x2 += (int) (120 * CalibrationMath.SPEC_CPM);
        feed();
        press(Button.A); // re-zero between gestures
        hdg = Math.toRadians(60);
        feed();
        press(Button.B);
        assertEquals(State.READY, flow.state());
        assertEquals(SignCheck.Latch.REVERSED, flow.signs().x());
        assertEquals(SignCheck.Latch.OK, flow.signs().imu());
        press(Button.B);
        String s = screen();
        assertTrue(s.contains("SIGN REVERSED: INVERT_X"));
        assertTrue(s.contains("1 REVERSED"));
        // latches survive leaving and re-entering
        open(Task.SIGNS);
        assertEquals(SignCheck.Latch.REVERSED, flow.signs().x());
    }

    @Test
    public void signsOnlyUpdateDuringSignsTask() {
        feed();
        open(Task.PUSH_X);
        press(Button.A);
        x -= 5000; x2 -= 5000;
        feed();
        assertEquals(SignCheck.Latch.UNSEEN, flow.signs().forward());
    }

    // ---------------------------------------------------------------- summary (T016)

    void threeXPushes() {
        feed();
        open(Task.PUSH_X);
        for (int i = 0; i < 3; i++) {
            pushToDistanceScreen(36600 + 10 * i, 0, 36650 + 10 * i);
            dialTo(72);
            press(Button.A);
            press(Button.A);
        }
        press(Button.B);
    }

    @Test
    public void summaryLineFormat() {
        threeXPushes();
        double[] v = flow.values("COUNTS_PER_MM_X");
        CalibrationMath.Stats st = CalibrationMath.stats(v);
        String expected = String.format(java.util.Locale.US,
                "COUNTS_PER_MM_X = %.3ff;   // [2026-12-19] CalibrateOdometryPods n=3 \u00b1%.2f%%: %.3f/%.3f/%.3f",
                st.mean, st.halfWidthPct(), v[0], v[1], v[2]);
        List<String> lines = flow.summaryLines("2026-12-19");
        assertEquals(expected, lines.get(0));
        assertTrue(lines.get(1).startsWith("COUNTS_PER_MM_X2 = "));
        assertEquals("// COUNTS_PER_MM_Y: MORE TRIALS n=0", lines.get(2));
    }

    @Test
    public void fewerThanThreeIsMoreTrialsWithNoPasteLine() {
        feed();
        open(Task.PUSH_X);
        pushToDistanceScreen(36600, 0, 36650);
        dialTo(72);
        press(Button.A);
        List<String> lines = flow.summaryLines("2026-12-19");
        assertEquals("// COUNTS_PER_MM_X: MORE TRIALS n=1", lines.get(0));
        for (String l : lines) assertFalse(l, l.contains(" = "));
    }

    @Test
    public void scalarNeedsBothDirectionsAndAveragesDirectionMeans() {
        feed();
        open(Task.SPIN);
        double[] f = {1.003, 1.0032, 1.0031};
        double[] dirs = {10, 10, -10};
        for (int i = 0; i < 3; i++) {
            spinTrial(dirs[i], f[i]);
            assertTrue(flow.lastSpin().reasons.toString(), flow.lastSpin().accepted);
            press(Button.A);
        }
        CalibrationFlow.Measured m = flow.measured().get(3);
        double ccwMean = (S0 / f[0] + S0 / f[1]) / 2, cw = S0 / f[2];
        assertEquals((ccwMean + cw) / 2, m.value, 1e-9);
        assertTrue(m.note, m.note.contains("1 CW + 2 CCW"));

        CalibrationFlowTest only = new CalibrationFlowTest();
        only.feed();
        only.open(Task.SPIN);
        for (int i = 0; i < 3; i++) { only.spinTrial(10, f[i]); only.press(Button.A); }
        CalibrationFlow.Measured m2 = only.flow.measured().get(3);
        assertEquals(CalibrationMath.Verdict.MORE_TRIALS, m2.verdict);
        assertTrue(m2.note.contains("need both"));
    }

    @Test
    public void oneLogRowPerEvaluatedTrial() {
        feed();
        open(Task.PUSH_X);
        pushToDistanceScreen(36600, 0, 36650);
        dialTo(72);
        press(Button.A); // accepted
        press(Button.A);
        pushToDistanceScreen(36600, 0, 37003);
        dialTo(72);
        press(Button.A); // rejected
        press(Button.Y); // undo the accepted one
        List<String> rows = flow.drainLog();
        assertEquals(3, rows.size());
        assertTrue(rows.get(0).contains(",PUSH X,ACCEPTED,"));
        assertTrue(rows.get(1).contains(",PUSH X,REJECTED,pods disagree: twist or slip,"));
        assertTrue(rows.get(1).contains("," + (x - 36600) + ",")); // raw start counts
        assertTrue(rows.get(2).contains(",PUSH X,UNDO,"));
        int cols = CalibrationFlow.LOG_HEADER.split(",", -1).length;
        for (String r : rows) assertEquals(r, cols, r.split(",", -1).length);
        assertTrue(flow.drainLog().isEmpty());
    }

    @Test
    public void summaryScreenShowsPasteLines() {
        threeXPushes();
        open(Task.SUMMARY);
        String s = screen();
        assertTrue(s.contains("COUNTS_PER_MM_X = "));
        assertTrue(s.contains("TRACK_WIDTH_MM MORE_TRIALS"));
        assertLabels(drawing(), "B", "^v<>AY");
    }

    @Test
    public void flipScreens() {
        seat(0);
        feed();
        open(Task.FLIP);
        String s = screen();
        assertTrue(s, s.contains("NO LIFT"));
        assertTrue(s.contains("Do SPIN first"));
        assertTrue(s.contains("board position OK"));
        press(Button.A);
        seat(Math.PI);
        feed();
        s = screen();
        assertTrue(s, s.contains("rotated 180.0 deg"));
        assertTrue(s.contains("B stop+evaluate"));
        press(Button.B);
        s = screen();
        assertTrue(s, s.contains("ACCEPTED"));
        assertTrue(s.contains("TCP X -36."));
        assertTrue(s.contains("TCP_OFFSET_MM_X: MORE_TRIALS"));
        press(Button.B);
        assertTrue(screen().contains("FLIP    n=1"));
    }
}
