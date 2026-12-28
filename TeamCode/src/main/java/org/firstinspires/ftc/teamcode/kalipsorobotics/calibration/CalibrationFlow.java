package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.Axis;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.FlipResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.PushResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.SpinResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.Stats;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.Verdict;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.OctoImu;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.OctoLocalizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.PodCounts;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Spec 006: the CalibrateOdometryPods state machine and session (data-model.md, CalibrationFlow).
 * Pure: buttons arrive already edge-detected, samples arrive from the spec 004 raw slots.
 * A never records anything in READY/RUNNING; only B ends a trial. A push is recorded by A on the
 * distance screen, which starts every trial at the clean preset (FR-005, FR-007).
 */
public final class CalibrationFlow {

    public enum State { MENU, READY, RUNNING, ENTER_DISTANCE, RESULT, SUMMARY }

    public enum Task {
        SIGNS("SIGNS"), PUSH_X("PUSH X"), PUSH_Y("PUSH Y"), SPIN("SPIN"), FLIP("FLIP"), SUMMARY("SUMMARY");
        public final String label;
        Task(String label) { this.label = label; }
    }

    public enum Button { A, B, Y, UP, DOWN, LEFT, RIGHT }

    /** Clean push length: 3 field tiles, seam to seam. Every push trial starts here; dpad only if the push missed. */
    public static final double DEFAULT_DISTANCE_IN = 72.0;
    public static final String LOG_HEADER = "t_s,task,outcome,reasons,start_x,start_y,start_x2,end_x,end_y,end_x2,"
            + "distance_mm,turns,reported_deg,cpm_x,cpm_x2,cpm_y,scalar,track_mm,invalid_samples,"
            + "board_x0,board_y0,hdg0_deg,board_x1,board_y1,hdg1_deg,rot_deg,tcp_x,tcp_y";
    /** Empty FLIP columns on push/spin/undo rows, so every row has the header's column count. */
    private static final String NO_FLIP = ",,,,,,,,,";

    // current constants (OctoConfig by default; injected in tests)
    final double curCpmX, curCpmX2, curCpmY, curScalar, curTrack, curTcpX, curTcpY;

    private State state = State.MENU;
    private Task selected = Task.SIGNS;
    private Task task = Task.SIGNS;
    private String message = "";

    // samples
    private long lastSeq = -1;
    private boolean latestOk = false;
    private PodCounts latest = null;
    private OctoImu latestImu = null;
    private OctoLocalizer latestLoc = OctoLocalizer.EMPTY;
    private long nowNanos, firstNanos = Long.MIN_VALUE;
    private int invalidCount = 0;
    private boolean still = false;
    private long stillSinceNanos = 0;

    // trial in progress
    private PodCounts baseline = null;
    private int invalidAtStart = 0;
    private final HeadingTracker tracker = new HeadingTracker();
    private PodCounts pendingEnd = null;
    private double pendingMaxDev = 0;
    private double distanceIn = DEFAULT_DISTANCE_IN;
    private OctoLocalizer baseLoc = OctoLocalizer.EMPTY;
    private double baseHeading = 0;

    // session
    private final List<PushResult> pushX = new ArrayList<>();
    private final List<PushResult> pushY = new ArrayList<>();
    private final List<SpinResult> spins = new ArrayList<>();
    private PushResult lastPush = null;
    private SpinResult lastSpin = null;
    private final List<FlipResult> flips = new ArrayList<>();
    private FlipResult lastFlip = null;
    private final SignCheck signs = new SignCheck();
    private final List<String> log = new ArrayList<>();

    public CalibrationFlow(double cpmX, double cpmX2, double cpmY, double scalar, double trackMm,
                           double tcpX, double tcpY) {
        curCpmX = cpmX; curCpmX2 = cpmX2; curCpmY = cpmY; curScalar = scalar; curTrack = trackMm;
        curTcpX = tcpX; curTcpY = tcpY;
    }

    /** Current values from OctoConfig: the constants applied to the board at every init. */
    public static CalibrationFlow fromOctoConfig() {
        return new CalibrationFlow(OctoConfig.COUNTS_PER_MM_X, OctoConfig.COUNTS_PER_MM_X2,
                OctoConfig.COUNTS_PER_MM_Y, OctoConfig.IMU_HEADING_SCALAR, OctoConfig.TRACK_WIDTH_MM,
                OctoConfig.TCP_OFFSET_MM_X, OctoConfig.TCP_OFFSET_MM_Y);
    }

    // ================================================================== inputs

    /** Pods and IMU must come from the same board read (same seq); a mismatched pair is skipped. */
    public void onSample(PodCounts p, OctoImu imu, long now) { onSample(p, imu, null, now); }

    /** Same, plus the board position from that read (FLIP only); a missing, mismatched or invalid one blocks only FLIP. */
    public void onSample(PodCounts p, OctoImu imu, OctoLocalizer loc, long now) {
        // seq 0 = the EMPTY sentinel: nothing published yet (the producer's seq starts at 1)
        if (p == null || imu == null || p.seq == 0 || p.seq != imu.seq || p.seq == lastSeq) return;
        lastSeq = p.seq;
        nowNanos = now;
        if (firstNanos == Long.MIN_VALUE) firstNanos = now;
        if (!p.valid || !imu.valid) {
            invalidCount++;
            latestOk = false;
            still = false; // IMU not RUNNING (or CRC bad): the settle countdown starts over
            latestLoc = OctoLocalizer.EMPTY;
            return;
        }
        latestOk = true;
        latestLoc = (loc != null && loc.seq == p.seq && loc.valid) ? loc : OctoLocalizer.EMPTY;
        latest = p;
        latestImu = imu;
        if (Math.abs(imu.turnRateRadS) < CalibrationMath.STILL_RAD_S) {
            if (!still) { still = true; stillSinceNanos = now; }
        } else {
            still = false;
        }
        if (state == State.RUNNING) {
            tracker.add(imu.headingRad);
            if (task == Task.SIGNS) signs.update(p, imu);
        }
    }

    public void onButton(Button b) {
        switch (state) {
            case MENU: onMenu(b); break;
            case READY: onReady(b); break;
            case RUNNING: onRunning(b); break;
            case ENTER_DISTANCE: onDistance(b); break;
            case RESULT: onResult(b); break;
            case SUMMARY: if (b == Button.B) toMenu(); break;
        }
    }

    private void onMenu(Button b) {
        Task[] all = Task.values();
        if (b == Button.UP) selected = all[(selected.ordinal() + all.length - 1) % all.length];
        else if (b == Button.DOWN) selected = all[(selected.ordinal() + 1) % all.length];
        else if (b == Button.A) {
            task = selected;
            message = "";
            state = (task == Task.SUMMARY) ? State.SUMMARY : State.READY;
        }
    }

    private void onReady(Button b) {
        if (b == Button.B) { toMenu(); return; }
        if (b != Button.A) return;
        if (!latestOk) { message = "no valid sensor data yet"; return; }
        if (task == Task.SPIN && settleRemainingS() > 0) {
            message = String.format(Locale.US, "keep still: %.1f s", settleRemainingS());
            return;
        }
        if (task == Task.FLIP && !latestLoc.valid) { message = "no valid board position yet"; return; }
        captureBaseline();
        state = State.RUNNING;
    }

    private void onRunning(Button b) {
        if (b == Button.A) {
            if (latestOk) { captureBaseline(); message = "re-zeroed"; }
            else message = "no valid sample: not re-zeroed";
            return;
        }
        if (b != Button.B) return;
        PodCounts end = latestOk ? latest : PodCounts.EMPTY; // EMPTY is invalid: trial rejects honestly
        message = "";
        switch (task) {
            case PUSH_X:
            case PUSH_Y:
                pendingEnd = end;
                pendingMaxDev = tracker.maxDeviation();
                distanceIn = DEFAULT_DISTANCE_IN;
                state = State.ENTER_DISTANCE;
                break;
            case SPIN:
                double[] cpm = trackCpm();
                lastSpin = CalibrationMath.evaluateSpin(tracker.total(), tracker.maxStep(), baseline, end,
                        cpm[0], cpm[1], curScalar);
                if (lastSpin.accepted) spins.add(lastSpin);
                logSpin(lastSpin);
                state = State.RESULT;
                break;
            case FLIP:
                lastFlip = CalibrationMath.evaluateFlip(baseLoc, baseHeading,
                        latestOk ? latestLoc : OctoLocalizer.EMPTY, latestImu.headingRad, tracker.total(), curTcpX, curTcpY);
                if (lastFlip.accepted) flips.add(lastFlip);
                logFlip(lastFlip, latestImu.headingRad);
                state = State.RESULT;
                break;
            default: // SIGNS: latches stay
                state = State.READY;
        }
    }

    private void onDistance(Button b) {
        switch (b) {
            case UP: adjust(1); break;
            case DOWN: adjust(-1); break;
            case RIGHT: adjust(1.0 / 16); break;
            case LEFT: adjust(-1.0 / 16); break;
            case B: state = State.READY; message = "trial discarded"; break;
            case A:
                if (distanceIn < CalibrationMath.MIN_PUSH_IN) {
                    message = String.format(Locale.US, "minimum %.0f in", CalibrationMath.MIN_PUSH_IN);
                    return;
                }
                Axis axis = task == Task.PUSH_X ? Axis.X : Axis.Y;
                lastPush = CalibrationMath.evaluatePush(axis, baseline, pendingEnd,
                        distanceIn * CalibrationMath.MM_PER_IN, pendingMaxDev);
                if (lastPush.accepted) (axis == Axis.X ? pushX : pushY).add(lastPush);
                logPush(lastPush);
                message = "";
                state = State.RESULT;
                break;
            default:
        }
    }

    private void adjust(double in) {
        distanceIn = Math.max(0, distanceIn + in);
    }

    private void onResult(Button b) {
        if (b == Button.A) { state = State.READY; message = ""; }
        else if (b == Button.B) toMenu();
        else if (b == Button.Y) undo();
    }

    private void undo() {
        List<?> list = task == Task.PUSH_X ? pushX : task == Task.PUSH_Y ? pushY : task == Task.SPIN ? spins
                : task == Task.FLIP ? flips : null;
        if (list == null || list.isEmpty()) { message = "nothing to undo"; return; }
        list.remove(list.size() - 1);
        message = "last accepted trial removed";
        log.add(String.format(Locale.US, "%.3f,%s,UNDO,,,,,,,,,,,,,,,,", tSeconds(), task.label) + NO_FLIP);
    }

    private void toMenu() { state = State.MENU; message = ""; }

    private void captureBaseline() {
        baseline = latest;
        tracker.reset(latestImu.headingRad);
        invalidAtStart = invalidCount;
        baseLoc = latestLoc;
        baseHeading = latestImu.headingRad;
        if (task == Task.SIGNS) signs.rezero(latest, latestImu);
    }

    // ================================================================== session values

    /** Counts per mm used to turn spin pod travel into mm: this session's if ready (FR-013), else OctoConfig's. */
    double[] trackCpm() {
        if (sessionCpmReady()) return new double[] {mean(values("COUNTS_PER_MM_X")), mean(values("COUNTS_PER_MM_X2"))};
        return new double[] {curCpmX, curCpmX2};
    }

    private boolean sessionCpmReady() {
        return CalibrationMath.ready(CalibrationMath.stats(values("COUNTS_PER_MM_X")), CalibrationMath.TARGET_CPM_PCT, true)
                && CalibrationMath.ready(CalibrationMath.stats(values("COUNTS_PER_MM_X2")), CalibrationMath.TARGET_CPM_PCT, true);
    }

    public String trackCpmSource() { return sessionCpmReady() ? "session" : "OctoConfig"; }

    /** Accepted trial values for one constant, in trial order. Track width uses the current mm source. */
    public double[] values(String name) {
        switch (name) {
            case "COUNTS_PER_MM_X": return pushValues(pushX, 0);
            case "COUNTS_PER_MM_X2": return pushValues(pushX, 1);
            case "COUNTS_PER_MM_Y": return pushValues(pushY, 2);
            case "IMU_HEADING_SCALAR": {
                double[] v = new double[spins.size()];
                for (int i = 0; i < v.length; i++) v[i] = spins.get(i).scalar;
                return v;
            }
            case "TRACK_WIDTH_MM": {
                double[] cpm = trackCpm();
                double[] v = new double[spins.size()];
                for (int i = 0; i < v.length; i++) v[i] = CalibrationMath.trackMm(spins.get(i), cpm[0], cpm[1]);
                return v;
            }
            case "TCP_OFFSET_MM_X":
            case "TCP_OFFSET_MM_Y": {
                boolean xs = name.endsWith("X");
                double[] v = new double[flips.size()];
                for (int i = 0; i < v.length; i++) v[i] = xs ? flips.get(i).tcpX : flips.get(i).tcpY;
                return v;
            }
            default: throw new IllegalArgumentException(name);
        }
    }

    private static double[] pushValues(List<PushResult> list, int which) {
        double[] v = new double[list.size()];
        for (int i = 0; i < v.length; i++) {
            PushResult r = list.get(i);
            v[i] = which == 0 ? r.cpmX : which == 1 ? r.cpmX2 : r.cpmY;
        }
        return v;
    }

    static double mean(double[] v) { return CalibrationMath.stats(v).mean; }

    /** One measured constant: values, statistics, value to paste, verdict (data-model.md "Measured constants"). */
    public static final class Measured {
        public final String name;
        public final double current, value, target;
        public final boolean targetIsPercent;
        public final double[] values;
        public final Stats stats;
        public final Verdict verdict;
        public final String note;

        Measured(String name, double current, double value, double[] values, Stats stats,
                 double target, boolean targetIsPercent, Verdict verdict, String note) {
            this.name = name; this.current = current; this.value = value; this.values = values;
            this.stats = stats; this.target = target; this.targetIsPercent = targetIsPercent;
            this.verdict = verdict; this.note = note;
        }

        /** Half-width as shown: percent for counts per mm and scalar, mm for track width. */
        public double shownHalfWidth() { return targetIsPercent ? stats.halfWidthPct() : stats.halfWidth; }
    }

    public List<Measured> measured() {
        List<Measured> out = new ArrayList<>();
        out.add(simple("COUNTS_PER_MM_X", curCpmX, CalibrationMath.TARGET_CPM_PCT, true, ""));
        out.add(simple("COUNTS_PER_MM_X2", curCpmX2, CalibrationMath.TARGET_CPM_PCT, true, ""));
        out.add(simple("COUNTS_PER_MM_Y", curCpmY, CalibrationMath.TARGET_CPM_PCT, true, ""));
        out.add(scalar());
        out.add(simple("TRACK_WIDTH_MM", curTrack, CalibrationMath.TARGET_TRACK_MM, false,
                "mm from " + trackCpmSource() + " counts/mm"));
        out.add(simple("TCP_OFFSET_MM_X", curTcpX, CalibrationMath.TARGET_TCP_MM, false, ""));
        out.add(simple("TCP_OFFSET_MM_Y", curTcpY, CalibrationMath.TARGET_TCP_MM, false, spins.isEmpty() ? ""
                : String.format(Locale.US, "cross-check: SPIN track/2 = %.1f", mean(values("TRACK_WIDTH_MM")) / 2)));
        return out;
    }

    private Measured simple(String name, double current, double target, boolean pct, String note) {
        double[] v = values(name);
        Stats s = CalibrationMath.stats(v);
        return new Measured(name, current, s.mean, v, s, target, pct,
                CalibrationMath.verdict(s, s.mean, current, target, pct), note);
    }

    /** Scalar = mean of the CW mean and the CCW mean; spread from all spins pooled; needs both directions (R6). */
    private Measured scalar() {
        double[] v = values("IMU_HEADING_SCALAR");
        List<Double> cw = new ArrayList<>(), ccw = new ArrayList<>();
        for (SpinResult r : spins) (r.ccw ? ccw : cw).add(r.scalar);
        Stats s = CalibrationMath.stats(v);
        boolean both = !cw.isEmpty() && !ccw.isEmpty();
        double value = both ? (meanOf(cw) + meanOf(ccw)) / 2 : s.mean;
        Verdict verdict = both
                ? CalibrationMath.verdict(s, value, curScalar, CalibrationMath.TARGET_SCALAR_PCT, true)
                : Verdict.MORE_TRIALS;
        String note = String.format(Locale.US, "%d CW + %d CCW%s", cw.size(), ccw.size(), both ? "" : " (need both)");
        return new Measured("IMU_HEADING_SCALAR", curScalar, value, v, s, CalibrationMath.TARGET_SCALAR_PCT, true, verdict, note);
    }

    private static double meanOf(List<Double> l) {
        double sum = 0;
        for (double d : l) sum += d;
        return sum / l.size();
    }

    // ================================================================== summary (US5)

    public String today() { return new SimpleDateFormat("yyyy-MM-dd", Locale.US).format(new Date()); }

    /**
     * One line per constant. Ready (KEEP or CHANGE): paste-ready, in the OctoConfig comment format
     * {@code NAME = valuef;   // [date] CalibrateOdometryPods n=K ±H: v1/v2/v3}. Not ready: a comment only.
     */
    public List<String> summaryLines(String date) {
        List<String> out = new ArrayList<>();
        for (Measured m : measured()) {
            if (m.verdict == Verdict.MORE_TRIALS) {
                out.add("// " + m.name + ": MORE TRIALS n=" + m.stats.n + (m.note.isEmpty() ? "" : " (" + m.note + ")"));
                continue;
            }
            StringBuilder trials = new StringBuilder();
            for (double v : m.values) trials.append(trials.length() == 0 ? "" : "/").append(CalibrationScreen.fmt(m.name, v));
            out.add(String.format(Locale.US, "%s = %sf;   // [%s] CalibrateOdometryPods n=%d \u00b1%s: %s",
                    m.name, pasteValue(m.name, m.value), date, m.stats.n, CalibrationScreen.hw(m), trials));
        }
        return out;
    }

    /** Paste decimals match OctoConfig: counts/mm 3, scalar 4, track 2, TCP offsets 1. */
    static String pasteValue(String name, double v) {
        if (name.startsWith("TCP")) return String.format(Locale.US, "%.1f", v);
        if (name.startsWith("COUNTS")) return String.format(Locale.US, "%.3f", v);
        if (name.startsWith("IMU")) return String.format(Locale.US, "%.4f", v);
        return String.format(Locale.US, "%.2f", v);
    }

    // ================================================================== log

    private double tSeconds() { return firstNanos == Long.MIN_VALUE ? 0 : (nowNanos - firstNanos) / 1e9; }

    private int trialInvalid() { return invalidCount - invalidAtStart; }

    private void logPush(PushResult r) {
        log.add(String.format(Locale.US, "%.3f,%s,%s,%s,%s,%s,%.2f,,,%.5f,%.5f,%.5f,,,%d",
                tSeconds(), task.label, r.accepted ? "ACCEPTED" : "REJECTED", String.join("; ", r.reasons),
                counts(r.start), counts(r.end), r.distanceMm, r.cpmX, r.cpmX2, r.cpmY, trialInvalid()) + NO_FLIP);
    }

    private void logSpin(SpinResult r) {
        log.add(String.format(Locale.US, "%.3f,%s,%s,%s,%s,%s,,%d,%.3f,,,,%.6f,%.3f,%d",
                tSeconds(), task.label, r.accepted ? "ACCEPTED" : "REJECTED", String.join("; ", r.reasons),
                counts(r.start), counts(r.end), r.n, Math.toDegrees(r.reportedRad), r.scalar, r.trackMm, trialInvalid()) + NO_FLIP);
    }

    private void logFlip(FlipResult r, double endHeading) {
        log.add(String.format(Locale.US, "%.3f,%s,%s,%s,,,,,,,,,,,,,,,%d,%d,%d,%.3f,%d,%d,%.3f,%.3f,%.2f,%.2f",
                tSeconds(), task.label, r.accepted ? "ACCEPTED" : "REJECTED", String.join("; ", r.reasons),
                trialInvalid(), r.start.xMm, r.start.yMm, Math.toDegrees(baseHeading),
                r.end.xMm, r.end.yMm, Math.toDegrees(endHeading), Math.toDegrees(r.rotationRad), r.tcpX, r.tcpY));
    }

    private static String counts(PodCounts p) { return p.x + "," + p.y + "," + p.x2; }

    /** Log rows since the last drain (the OpMode writes them to the CSV). */
    public List<String> drainLog() {
        List<String> out = new ArrayList<>(log);
        log.clear();
        return out;
    }

    // ================================================================== read-only state

    public State state() { return state; }
    public Task selected() { return selected; }
    public Task task() { return task; }
    public String message() { return message; }
    public PodCounts latest() { return latest; }
    public OctoImu latestImu() { return latestImu; }
    public boolean latestOk() { return latestOk; }
    public PodCounts baseline() { return baseline; }
    public HeadingTracker tracker() { return tracker; }
    public int invalidCount() { return invalidCount; }
    public int trialInvalidCount() { return trialInvalid(); }
    public double distanceIn() { return distanceIn; }
    public PushResult lastPush() { return lastPush; }
    public SpinResult lastSpin() { return lastSpin; }
    public FlipResult lastFlip() { return lastFlip; }
    public OctoLocalizer latestLoc() { return latestLoc; }
    public OctoLocalizer baseLoc() { return baseLoc; }
    public double baseHeading() { return baseHeading; }
    public SignCheck signs() { return signs; }

    public int acceptedCount(Task t) {
        switch (t) {
            case PUSH_X: return pushX.size();
            case PUSH_Y: return pushY.size();
            case SPIN: return spins.size();
            case FLIP: return flips.size();
            default: return 0;
        }
    }

    /** Seconds of stillness still needed before a spin may start; SETTLE_S when not still or not RUNNING. */
    public double settleRemainingS() {
        if (!still || !latestOk) return CalibrationMath.SETTLE_S;
        return Math.max(0, CalibrationMath.SETTLE_S - (nowNanos - stillSinceNanos) / 1e9);
    }
}
