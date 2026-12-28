package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.Axis;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.PushResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.SpinResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.Stats;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.Verdict;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.PodCounts;
import org.junit.Test;

/** Spec 006 T002: statistics and verdicts. */
public class CalibrationMathTest {

    @Test
    public void statsOfOneTwoThree() {
        Stats s = CalibrationMath.stats(new double[] {1, 2, 3});
        assertEquals(3, s.n);
        assertEquals(2.0, s.mean, 1e-12);
        assertEquals(1.0, s.std, 1e-12);
        assertEquals(4.303 / Math.sqrt(3), s.halfWidth, 1e-12);
    }

    @Test
    public void singleValueHasZeroStdAndInfiniteHalfWidth() {
        Stats s = CalibrationMath.stats(new double[] {5});
        assertEquals(1, s.n);
        assertEquals(5.0, s.mean, 0);
        assertEquals(0.0, s.std, 0);
        assertTrue(Double.isInfinite(s.halfWidth));
    }

    @Test
    public void emptyStatsHaveNoData() {
        Stats s = CalibrationMath.stats(new double[0]);
        assertEquals(0, s.n);
        assertTrue(Double.isNaN(s.mean));
        assertTrue(Double.isInfinite(s.halfWidth));
    }

    @Test
    public void tTableValues() {
        assertEquals(12.706, CalibrationMath.tValue(1), 0);
        assertEquals(4.303, CalibrationMath.tValue(2), 0);
        assertEquals(2.042, CalibrationMath.tValue(30), 0);
        assertEquals(2.042, CalibrationMath.tValue(31), 0);
        assertEquals(2.042, CalibrationMath.tValue(500), 0);
    }

    // ---- verdict, percent mode (counts per mm: target 1.0 %)

    private static final double[] TIGHT_CPM = {20.00, 20.01, 20.02}; // hw ~0.0248 = 0.124 %

    @Test
    public void verdictKeepAtExactlyHalfWidth_percent() {
        Stats s = CalibrationMath.stats(TIGHT_CPM);
        assertEquals(Verdict.KEEP, CalibrationMath.verdict(s, s.mean + s.halfWidth, 1.0, true));
        assertEquals(Verdict.KEEP, CalibrationMath.verdict(s, s.mean - s.halfWidth, 1.0, true));
    }

    @Test
    public void verdictChangeJustAboveHalfWidth_percent() {
        Stats s = CalibrationMath.stats(TIGHT_CPM);
        assertEquals(Verdict.CHANGE, CalibrationMath.verdict(s, s.mean + s.halfWidth * 1.001, 1.0, true));
    }

    @Test
    public void verdictMoreTrialsWhenTooFew_percent() {
        Stats s = CalibrationMath.stats(new double[] {20.00, 20.01});
        assertEquals(Verdict.MORE_TRIALS, CalibrationMath.verdict(s, 20.0, 1.0, true));
    }

    @Test
    public void verdictMoreTrialsWhenSpreadOverTarget_percent() {
        // The 2026-12-10 X trials: hw about 2.1 %, over the 1 % target.
        Stats s = CalibrationMath.stats(new double[] {20.178, 20.026, 19.834});
        assertEquals(Verdict.MORE_TRIALS, CalibrationMath.verdict(s, 20.013, 1.0, true));
    }

    // ---- verdict, mm mode (track width: target 1.5 mm)

    private static final double[] TIGHT_TRACK = {152.0, 152.5, 153.0}; // hw ~1.242 mm

    @Test
    public void verdictKeepAtExactlyHalfWidth_mm() {
        Stats s = CalibrationMath.stats(TIGHT_TRACK);
        assertEquals(Verdict.KEEP, CalibrationMath.verdict(s, s.mean + s.halfWidth, 1.5, false));
    }

    @Test
    public void verdictChangeJustAboveHalfWidth_mm() {
        Stats s = CalibrationMath.stats(TIGHT_TRACK);
        assertEquals(Verdict.CHANGE, CalibrationMath.verdict(s, s.mean - s.halfWidth - 0.01, 1.5, false));
    }

    @Test
    public void verdictMoreTrials_mm() {
        assertEquals(Verdict.MORE_TRIALS,
                CalibrationMath.verdict(CalibrationMath.stats(new double[] {152, 153}), 152.5, 1.5, false));
        // hw = 4.303 * 2 / sqrt(3) = 4.97 mm > 1.5
        assertEquals(Verdict.MORE_TRIALS,
                CalibrationMath.verdict(CalibrationMath.stats(new double[] {150, 152, 154}), 152, 1.5, false));
    }

    @Test
    public void limitsMatchDataModel() {
        assertEquals(2000.0 / (Math.PI * 32.0), CalibrationMath.SPEC_CPM, 1e-12);
        assertEquals(48.0, CalibrationMath.MIN_PUSH_IN, 0);
        assertEquals(3, CalibrationMath.MIN_TRIALS);
        assertFalse(CalibrationMath.SCALAR_MIN >= CalibrationMath.SCALAR_MAX);
    }

    // ======================================================================= push (T006)

    private static final double MM72 = 72 * 25.4; // 1828.8
    private static final PodCounts START = pods(1000, -500, 2000);

    private static PodCounts pods(int x, int y, int x2) { return new PodCounts(1, 0, true, x, y, x2); }

    private static PodCounts moved(int dx, int dy, int dx2) {
        return pods(START.x + dx, START.y + dy, START.x2 + dx2);
    }

    private static PushResult pushX(int dx, int dy, int dx2, double maxDevRad) {
        return CalibrationMath.evaluatePush(Axis.X, START, moved(dx, dy, dx2), MM72, maxDevRad);
    }

    @Test
    public void cleanXPush() {
        PushResult r = pushX(36600, 0, 36650, 0);
        assertTrue(r.reasons.toString(), r.accepted);
        assertTrue(r.reasons.isEmpty());
        assertEquals(36600 / 1828.8, r.cpmX, 1e-9);
        assertEquals(36650 / 1828.8, r.cpmX2, 1e-9);
        assertTrue(Double.isNaN(r.cpmY));
    }

    @Test
    public void cleanYPush() {
        PushResult r = CalibrationMath.evaluatePush(Axis.Y, START, moved(0, 36500, 0), MM72, 0);
        assertTrue(r.reasons.toString(), r.accepted);
        assertEquals(36500 / 1828.8, r.cpmY, 1e-9);
        assertTrue(Double.isNaN(r.cpmX));
    }

    @Test
    public void pushRobotTurned() {
        PushResult r = pushX(36600, 0, 36650, Math.toRadians(2.1));
        assertFalse(r.accepted);
        assertTrue(r.reasons.contains("robot turned"));
        assertEquals(1, r.reasons.size());
    }

    @Test
    public void pushNotStraight() {
        int dy = (int) Math.ceil(0.031 * MM72 * CalibrationMath.SPEC_CPM);
        PushResult r = pushX(36600, dy, 36650, 0);
        assertFalse(r.accepted);
        assertTrue(r.reasons.contains("push not straight"));
        // Y push: perpendicular = mean of X pods
        PushResult ry = CalibrationMath.evaluatePush(Axis.Y, START, moved(dy, 36500, dy), MM72, 0);
        assertTrue(ry.reasons.contains("push not straight"));
    }

    @Test
    public void pushPodsDisagree() {
        PushResult r = pushX(36600, 0, 37003, 0); // 1.1 % apart
        assertFalse(r.accepted);
        assertTrue(r.reasons.contains("pods disagree: twist or slip"));
    }

    @Test
    public void pushOffSpec() {
        int c = (int) Math.round(CalibrationMath.SPEC_CPM * 1.031 * MM72);
        PushResult r = pushX(c, 0, c, 0);
        assertFalse(r.accepted);
        assertTrue(r.reasons.contains("check pod or tape"));
    }

    @Test
    public void pushCountedBackwards() {
        PushResult r = pushX(-36600, 0, -36650, 0);
        assertFalse(r.accepted);
        assertTrue(r.reasons.contains("pod counted backwards"));
    }

    @Test
    public void pushInvalidSample() {
        PodCounts badStart = new PodCounts(1, 0, false, 1000, -500, 2000);
        PushResult r = CalibrationMath.evaluatePush(Axis.X, badStart, moved(36600, 0, 36650), MM72, 0);
        assertFalse(r.accepted);
        assertTrue(r.reasons.contains("invalid sample"));
        PodCounts badEnd = new PodCounts(2, 0, false, 37600, -500, 38650);
        assertTrue(CalibrationMath.evaluatePush(Axis.X, START, badEnd, MM72, 0).reasons.contains("invalid sample"));
    }

    @Test
    public void pushReportsEveryReason() {
        PushResult r = pushX(36600, 5000, 37500, Math.toRadians(5));
        assertTrue(r.reasons.contains("robot turned"));
        assertTrue(r.reasons.contains("push not straight"));
        assertTrue(r.reasons.contains("pods disagree: twist or slip"));
    }

    // ======================================================================= spin (T008)

    private static final double TRACK = 152.59;
    private static final double CPM = 20.0;
    private static final double S0 = 1.0204;

    /**
     * Synthetic spin from geometry: board frame x fwd / y left / CCW+. The right pod X sits at
     * y = -track/2 and rolls +track/2 * theta; the left pod X2 rolls -track/2 * theta.
     * (tasks.md T008 originally used the full track per pod, which would give 2x track.)
     */
    private static SpinResult spin(double trueTheta, double reportedTotal, double maxStep, double scalar) {
        int dx = (int) Math.round(TRACK / 2 * trueTheta * CPM);
        int dx2 = (int) Math.round(-TRACK / 2 * trueTheta * CPM);
        return CalibrationMath.evaluateSpin(reportedTotal, maxStep, START, moved(dx, 0, dx2), CPM, CPM, scalar);
    }

    @Test
    public void cleanCcwSpin() {
        double theta = 20 * Math.PI, reported = theta * 1.003;
        SpinResult r = spin(theta, reported, 0.13, S0);
        assertTrue(r.reasons.toString(), r.accepted);
        assertEquals(10, r.n);
        assertTrue(r.ccw);
        assertEquals(S0 * theta / reported, r.scalar, 1e-12);
        assertEquals(TRACK, r.trackMm, 1e-3); // integer counts: <= 0.5 count rounding
        // Same counts through the existing, robot-proven derivation.
        int dx = (int) Math.round(TRACK / 2 * theta * CPM), dx2 = (int) Math.round(-TRACK / 2 * theta * CPM);
        double[] g = OctoConfig.spinGeometry(dx, dx2, 0, Math.toDegrees(reported), 10, CPM, CPM, CPM);
        assertEquals(g[3], r.trackMm, 1e-9);
    }

    @Test
    public void cleanCwSpin() {
        double theta = -20 * Math.PI, reported = theta * 1.003;
        SpinResult r = spin(theta, reported, 0.13, S0);
        assertTrue(r.reasons.toString(), r.accepted);
        assertEquals(10, r.n);
        assertFalse(r.ccw);
        assertEquals(S0 / 1.003, r.scalar, 1e-12);
        assertEquals(TRACK, r.trackMm, 1e-3);
    }

    @Test
    public void spinNotSquare() {
        SpinResult r = spin(20 * Math.PI, 2 * Math.PI * 10.15, 0.13, S0);
        assertFalse(r.accepted);
        assertTrue(r.reasons.contains("not square to the wall"));
    }

    @Test
    public void spinTooFewTurns() {
        SpinResult r = spin(8 * Math.PI, 8 * Math.PI, 0.13, S0);
        assertFalse(r.accepted);
        assertTrue(r.reasons.contains("too few turns"));
        SpinResult zero = spin(0, 0.01, 0.01, S0);
        assertTrue(zero.reasons.contains("too few turns"));
    }

    @Test
    public void spinDataGap() {
        SpinResult r = spin(20 * Math.PI, 20 * Math.PI, Math.PI / 2 + 0.01, S0);
        assertFalse(r.accepted);
        assertTrue(r.reasons.contains("data gap"));
    }

    @Test
    public void spinScalarOutOfRange() {
        SpinResult r = spin(20 * Math.PI, 20 * Math.PI, 0.13, 1.12);
        assertFalse(r.accepted);
        assertEquals(1.12, r.scalar, 1e-12);
        assertTrue(r.reasons.contains("scalar out of range"));
    }

    @Test
    public void spinTrackOutOfRange() {
        double theta = 20 * Math.PI;
        int dx = (int) Math.round(45 * theta * CPM), dx2 = (int) Math.round(-45 * theta * CPM); // track 90
        SpinResult r = CalibrationMath.evaluateSpin(theta, 0.13, START, moved(dx, 0, dx2), CPM, CPM, S0);
        assertFalse(r.accepted);
        assertEquals(90, r.trackMm, 1e-3);
        assertTrue(r.reasons.contains("track width out of range"));
    }

    @Test
    public void spinPodsNotOpposite() {
        double theta = 20 * Math.PI;
        int d = (int) Math.round(TRACK / 2 * theta * CPM);
        SpinResult r = CalibrationMath.evaluateSpin(theta, 0.13, START, moved(d, 0, d), CPM, CPM, S0);
        assertFalse(r.accepted);
        assertTrue(r.reasons.contains("pods not opposite: check ports"));
        // Both pods opposite but swapped (X backwards for a CCW spin) also fails.
        SpinResult swapped = CalibrationMath.evaluateSpin(theta, 0.13, START, moved(-d, 0, d), CPM, CPM, S0);
        assertTrue(swapped.reasons.contains("pods not opposite: check ports"));
    }

    @Test
    public void spinInvalidSample() {
        PodCounts bad = new PodCounts(1, 0, false, 0, 0, 0);
        SpinResult r = CalibrationMath.evaluateSpin(20 * Math.PI, 0.1, bad, START, CPM, CPM, S0);
        assertFalse(r.accepted);
        assertTrue(r.reasons.contains("invalid sample"));
    }
}
