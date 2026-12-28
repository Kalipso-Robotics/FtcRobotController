package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection;

import android.util.Log;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;

import java.io.IOException;
import java.util.List;

/**
 * Spec 008: runs every odometry method side by side from the same raw sample, so their drift can
 * be compared run after run. Opt-in per OpMode through
 * {@code OpModeUtilities.startOdometry(..., start, true)}; match OpModes never construct one.
 *
 * <p>Three headings, all CW-positive like the match pose (research R1/R2), each accumulated from
 * wrapped deltas: OCTO (board gyro, mirror applied), HUB (Control Hub gyro, negated, deltas / 1.032)
 * and POD ((left - right) / track).
 *
 * <p>Five poses: BOARD (the board localizer's motion since seeding, never rezeroed), MATCH (the live
 * match pose, rezeroes included) and three dead-reckoning tracks running last year's Odometry arc
 * math with this robot's OctoConfig geometry, one per heading source: WHEEL (pod), WHEEL_HUB (hub)
 * and WHEEL_FUSED (spec 009: each tick's heading change from a 2-of-3 vote, see HeadingVote).
 * Forward motion uses both X pods.
 *
 * <p>Everything starts at the start pose and integrates nothing on the first valid sample (R4: the
 * old CompareOdometryTest integrated the whole count register on its first loop). Match rezeroes
 * are logged as events and never move the estimators.
 *
 * <p>Output: RobotLogs/OdoCompare_&lt;time&gt;.csv, one row per tick plus event rows (see
 * specs/008-odometry-comparer/contracts/output-format.md, v2 changes in specs/009-fused-heading), and logcat tag OdoCompare at ~10 Hz.
 */
@Config
public class OdometryComparer {

    // Spec 009 vote knobs (tuned, not measured). Copied when a comparer is built and written into
    // the CSV header, so one file always runs one set of values (research R6).
    /** Heading changes are compared over this much history. */
    public static double WINDOW_MS = 100;
    /** Two sources agree when their window changes differ by <= TOL_ABS_DEG + TOL_REL x the larger
     *  change. TOL_REL must be >= hub step time / window: a stepped hub is off by up to rate x step. */
    public static double TOL_ABS_DEG = 1.5;
    public static double TOL_REL = 0.15;
    /** A gyro that agreed with nobody stays distrusted this long after the last such tick. */
    public static double HOLD_MS = 500;

    /** Hub IMU over-reads rotation by 3.2%: hub yaw / octo heading fit 1.0321 and 1.0317 in the
     *  2026-10-03 laps (pods agree with octo within 0.3%). Measured, not tuned. Re-fit from hub_yaw. */
    public static final double HUB_IMU_HEADING_SCALAR = 1.032;

    /** Logcat lines on/off. Independent of KLog debug, which stays on in matches. */
    static final boolean LOGCAT = true;
    static final long LOGCAT_PERIOD_MS = 100;
    static final int FLUSH_EVERY_ROWS = 50;
    static final String TAG = "OdoCompare";

    private static final double SIGN = OctoConfig.MIRROR_BOARD_FRAME ? -1.0 : 1.0;
    private static final double TRACK = OctoConfig.TRACK_WIDTH_MM;
    /** Right parallel pod's distance to the RIGHT of the tracking centre. */
    private static final double RIGHT_POD = -SIGN * OctoConfig.TCP_OFFSET_MM_Y;
    /** Perpendicular pod's distance FORWARD of the tracking centre. */
    private static final double PERP_FWD = -OctoConfig.TCP_OFFSET_MM_X;

    static final String COLUMNS = "type,seq,t_ns,board_valid,hub_valid,"
            + "raw_x,raw_y,raw_x2,octo_h,octo_w,hub_yaw,hub_w,board_x,board_y,"
            + "head_octo,head_hub,head_pod,"
            + "board_x_f,board_y_f,board_th,match_x,match_y,match_th,"
            + "wheel_x,wheel_y,wheel_th,whub_x,whub_y,whub_th,wfused_x,wfused_y,wfused_th,fused_src,"
            + "interval_ms,read_ms";

    private static final String[] POSE_NAMES = {"board", "match", "wheel", "whub", "wfused"};
    private static final String[] HEAD_NAMES = {"head_octo", "head_hub", "head_pod"};
    /** Start index of each pose's (x, y, th) error in mark()'s result, then the 3 heading errors. */
    public static final int E_BOARD = 0, E_MATCH = 3, E_WHEEL = 6, E_WHUB = 9, E_WFUSED = 12, E_HEAD = 15;

    /** An immutable pose, mm and rad. Not Position: that allocates four PID controllers. */
    public static final class P {
        public final double x, y, th;

        P(double x, double y, double th) {
            this.x = x;
            this.y = y;
            this.th = th;
        }

        static P of(Position p) {
            return new P(p.getX(), p.getY(), p.getTheta());
        }
    }

    /** One tick's results. Built then published through a volatile field; never changed after. */
    public static final class Snapshot {
        public long seq, tNanos;
        public boolean boardValid, hubValid, fileOk;
        public int rawX, rawY, rawX2;
        public double octoH, octoW, hubYaw, hubW, boardX, boardY;
        public double headOcto, headHub, headPod;
        public P board, match, wheel, wheelHub, wheelFused;
        /** Heading source WHEEL_FUSED used on this tick: 'o', 'h' or 'p' (spec 009). */
        public char fusedSrc = 'o';
        /** Widest x/y gap between BOARD, WHEEL, WHEEL_HUB and WHEEL_FUSED, and between the 3 headings. */
        public double spreadMM, spreadHeadRad;
        public double intervalMs, readMs;
    }

    /** One dead-reckoning estimator: last year's Odometry arc step, dTheta supplied (research R3). */
    static final class Track {
        double x, y, th;

        void set(P p) {
            x = p.x;
            y = p.y;
            th = p.th;
        }

        P pose() {
            return new P(x, y, th);
        }

        void step(double dRightMM, double dLeftMM, double dBackMM, double dTheta) {
            // Forward motion of the tracking centre: each pod weighted by its distance from the other.
            double dx = ((TRACK - RIGHT_POD) * dRightMM + RIGHT_POD * dLeftMM) / TRACK;
            double dy = dBackMM - PERP_FWD * dTheta;
            double relX = dx, relY = dy;
            if (Math.abs(dTheta) >= 1e-4) { // linearToArcDelta
                double forwardRadius = dx / dTheta;
                double strafeRadius = dy / dTheta;
                relX = forwardRadius * Math.sin(dTheta) - strafeRadius * (1 - Math.cos(dTheta));
                relY = strafeRadius * Math.sin(dTheta) + forwardRadius * (1 - Math.cos(dTheta));
            }
            // Into the field frame by the PREVIOUS heading, then integrate.
            double sin = Math.sin(th), cos = Math.cos(th);
            x += relX * cos - relY * sin;
            y += relY * cos + relX * sin;
            th += dTheta;
        }
    }

    /**
     * Spec 009: 2-of-3 vote over the octo, hub and pod headings (research R1-R4). Each tick, every
     * source's change over the last window is compared pairwise; a gyro that agrees with no other
     * eligible source is flagged and stays distrusted for the hold time. The fused heading uses the
     * first trusted of octo, hub, pod. The hub is eligible only when valid on every tick in the
     * window. Pure: no SDK, no clock.
     */
    static final class HeadingVote {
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

        HeadingVote(long windowNs, double tolAbsRad, double tolRel, long holdNs) {
            this.windowNs = windowNs;
            this.tolAbsRad = tolAbsRad;
            this.tolRel = tolRel;
            this.holdNs = holdNs;
            clear();
        }

        void clear() {
            n = 0;
            head = -1;
            octoFlagNs = hubFlagNs = NEVER;
            src = 'o';
        }

        char src() {
            return src;
        }

        /** Cumulative headings including this tick's change; returns 'o', 'h' or 'p'. */
        char choose(long tNs, double cumOcto, double cumHub, boolean hubValid, double cumPod) {
            head = (head + 1) % SIZE;
            t[head] = tNs;
            o[head] = cumOcto;
            h[head] = cumHub;
            p[head] = cumPod;
            hubOk[head] = hubValid;
            if (n < SIZE) n++;

            int oldest = head;
            boolean hubElig = hubValid;
            for (int k = 1; k < n; k++) {
                int i = (head - k + SIZE) % SIZE;
                if (t[i] < tNs - windowNs) break;
                oldest = i;
                hubElig &= hubOk[i];
            }

            if (oldest != head) { // at least two samples: vote
                double dO = o[head] - o[oldest], dH = h[head] - h[oldest], dP = p[head] - p[oldest];
                boolean oh = hubElig && agree(dO, dH);
                boolean op = agree(dO, dP);
                boolean hp = hubElig && agree(dH, dP);
                if (!oh && !op) octoFlagNs = tNs;
                if (hubElig && !oh && !hp) hubFlagNs = tNs;
            }
            boolean octoTrusted = octoFlagNs == NEVER || tNs - octoFlagNs >= holdNs;
            boolean hubTrusted = hubElig && (hubFlagNs == NEVER || tNs - hubFlagNs >= holdNs);
            src = octoTrusted ? 'o' : hubTrusted ? 'h' : 'p';
            return src;
        }

        private boolean agree(double a, double b) {
            return Math.abs(a - b) <= tolAbsRad + tolRel * Math.max(Math.abs(a), Math.abs(b));
        }
    }

    private final KFileWriter file;
    private final List<String> testLines;
    private final boolean fileOk;
    private final StringBuilder sb = new StringBuilder(512);
    private final Track wheel = new Track(), wheelHub = new Track(), wheelFused = new Track();
    /** Knobs copied once, at construction (research R6). */
    private final double windowMs = WINDOW_MS, tolAbsDeg = TOL_ABS_DEG, tolRel = TOL_REL, holdMs = HOLD_MS;
    private final HeadingVote vote = new HeadingVote((long) (windowMs * 1e6), Math.toRadians(tolAbsDeg),
            tolRel, (long) (holdMs * 1e6));

    private P start;
    private double headOcto, headHub, headPod;
    private boolean seeded, hubSeeded, closed;
    private char lastSrc = 'o';
    private int prevX, prevY, prevX2;
    private double prevOctoRaw, prevHubRaw, board0X, board0Y, board0Th;
    private int rowsSinceFlush;
    private long lastLogcatNanos;
    private volatile Snapshot snapshot;

    /** Opens RobotLogs/OdoCompare_&lt;time&gt;.csv. A file failure is logged, not thrown: the
     *  comparer keeps computing (telemetry still works) and getSnapshot().fileOk is false. */
    public OdometryComparer(OpModeUtilities opModeUtilities, Position start) {
        this(start, openFile(opModeUtilities), null);
    }

    /** Tests: rows go to the list instead of a file. */
    OdometryComparer(Position start, List<String> lines) {
        this(start, null, lines);
    }

    private OdometryComparer(Position start, KFileWriter file, List<String> testLines) {
        this.file = file;
        this.testLines = testLines;
        this.fileOk = file != null || testLines != null;
        setAll(P.of(start));
        writeHeader();
        Snapshot s = new Snapshot();
        fill(s, null, null, null, 0, 0, null, Double.NaN, Double.NaN);
        snapshot = s;
    }

    private static KFileWriter openFile(OpModeUtilities opModeUtilities) {
        try {
            return new KFileWriter(TAG, opModeUtilities);
        } catch (RuntimeException e) {
            Log.e(TAG, "OdoCompare file could not be opened; comparing without a file", e);
            return null;
        }
    }

    private void setAll(P p) {
        start = p;
        wheel.set(p);
        wheelHub.set(p);
        wheelFused.set(p);
        headOcto = headHub = headPod = p.th;
        seeded = hubSeeded = false;
        vote.clear();
        lastSrc = 'o';
    }

    private void writeHeader() {
        writeLine("# OdoCompare v2  heading=CW+ rad  units=mm  poses=field frame");
        writeLine("# cpm_x=" + OctoConfig.COUNTS_PER_MM_X + " cpm_x2=" + OctoConfig.COUNTS_PER_MM_X2
                + " cpm_y=" + OctoConfig.COUNTS_PER_MM_Y + " track=" + OctoConfig.TRACK_WIDTH_MM
                + " tcp_x=" + OctoConfig.TCP_OFFSET_MM_X + " tcp_y=" + OctoConfig.TCP_OFFSET_MM_Y
                + " right_pod=" + RIGHT_POD + " perp_fwd=" + PERP_FWD
                + " octo_scalar=" + OctoConfig.IMU_HEADING_SCALAR + " hub_scalar=" + HUB_IMU_HEADING_SCALAR
                + " mirror=" + (OctoConfig.MIRROR_BOARD_FRAME ? 1 : 0));
        writeLine("# fuse window_ms=" + windowMs + " tol_abs_deg=" + tolAbsDeg + " tol_rel=" + tolRel
                + " hold_ms=" + holdMs);
        writeLine("# start x=" + start.x + " y=" + start.y + " th=" + start.th);
        StringBuilder e = new StringBuilder("# E rows: type,seq,t_ns,kind,truth_x,truth_y,truth_th");
        for (String n : POSE_NAMES) e.append(",err_").append(n).append("_x,err_").append(n)
                .append("_y,err_").append(n).append("_th");
        for (String n : HEAD_NAMES) e.append(",err_").append(n);
        writeLine(e.toString());
        writeLine(COLUMNS);
    }

    /**
     * One board read (odometry thread). pods/octo are the same read; hub is this tick's hub read
     * (or EMPTY). boardX/boardY: the board pose in the robot frame (OctoConfig.toRobotFrame).
     * Integrates only when pods and octo are valid, after the first valid sample seeded.
     */
    public synchronized void update(RawSensors.PodCounts pods, RawSensors.OctoImu octo, RawSensors.HubImu hub,
                                    double boardX, double boardY, Position match,
                                    double intervalMs, double readMs) {
        if (closed) return;
        boolean boardValid = pods.valid && octo.valid;
        if (boardValid) {
            double octoRaw = SIGN * octo.headingRad;
            if (!seeded) {
                prevX = pods.x;
                prevY = pods.y;
                prevX2 = pods.x2;
                prevOctoRaw = octoRaw;
                board0X = boardX;
                board0Y = boardY;
                board0Th = octoRaw;
                seeded = true;
                hubSeeded = false;
            } else {
                // Subtract as ints, convert in double (int / float would be float division).
                double dRight = (pods.x - prevX) / (double) OctoConfig.COUNTS_PER_MM_X;
                double dLeft = (pods.x2 - prevX2) / (double) OctoConfig.COUNTS_PER_MM_X2;
                double dBack = SIGN * (pods.y - prevY) / (double) OctoConfig.COUNTS_PER_MM_Y;
                prevX = pods.x;
                prevY = pods.y;
                prevX2 = pods.x2;

                double dPod = MathFunctions.angleWrapRad((dLeft - dRight) / TRACK);
                double dOcto = MathFunctions.angleWrapRad(octoRaw - prevOctoRaw);
                prevOctoRaw = octoRaw;
                double dHub = 0;
                if (hub.valid && hubSeeded) {
                    double hubRaw = -hub.yawRad;
                    dHub = MathFunctions.angleWrapRad(hubRaw - prevHubRaw) / HUB_IMU_HEADING_SCALAR;
                    prevHubRaw = hubRaw;
                }
                headPod += dPod;
                headHub += dHub;
                headOcto += dOcto;
                // hubSeeded is still last tick's value here, so hubOk is true exactly when dHub was taken.
                char src = vote.choose(pods.tNanos, headOcto, headHub, hub.valid && hubSeeded, headPod);
                wheel.step(dRight, dLeft, dBack, dPod);
                wheelHub.step(dRight, dLeft, dBack, dHub);
                wheelFused.step(dRight, dLeft, dBack, src == 'o' ? dOcto : src == 'h' ? dHub : dPod);
                if (src != lastSrc) { // rare thanks to the hold; logged at once (research R5)
                    lastSrc = src;
                    event("fused_" + src, wheelFused.pose(), null);
                }
            }
            if (hub.valid && !hubSeeded) { // held while invalid: the next valid read catches up
                prevHubRaw = -hub.yawRad;
                hubSeeded = true;
            }
        }

        Snapshot s = new Snapshot();
        fill(s, pods, octo, hub, boardX, boardY, match, intervalMs, readMs);
        snapshot = s;

        sb.setLength(0);
        appendTickRow(sb, s);
        writeLine(sb.toString());

        if (LOGCAT && pods.tNanos - lastLogcatNanos >= LOGCAT_PERIOD_MS * 1_000_000L) {
            lastLogcatNanos = pods.tNanos;
            Log.i(TAG, logcatTick(s));
        }
    }

    private void fill(Snapshot s, RawSensors.PodCounts pods, RawSensors.OctoImu octo, RawSensors.HubImu hub,
                      double boardX, double boardY, Position match, double intervalMs, double readMs) {
        Snapshot last = snapshot;
        if (pods != null) {
            s.seq = pods.seq;
            s.tNanos = pods.tNanos;
            s.boardValid = pods.valid && octo.valid;
            s.rawX = pods.x;
            s.rawY = pods.y;
            s.rawX2 = pods.x2;
            s.octoH = octo.headingRad;
            s.octoW = octo.turnRateRadS;
            s.hubValid = hub.valid;
            s.hubYaw = hub.yawRad;
            s.hubW = hub.yawRateRadS;
            s.boardX = boardX;
            s.boardY = boardY;
        } else if (last != null) { // reset between ticks: keep the last raw facts
            s.seq = last.seq;
            s.tNanos = last.tNanos;
            s.boardValid = last.boardValid;
            s.rawX = last.rawX;
            s.rawY = last.rawY;
            s.rawX2 = last.rawX2;
            s.octoH = last.octoH;
            s.octoW = last.octoW;
            s.hubValid = last.hubValid;
            s.hubYaw = last.hubYaw;
            s.hubW = last.hubW;
            s.boardX = last.boardX;
            s.boardY = last.boardY;
        }
        s.fileOk = fileOk;
        s.headOcto = headOcto;
        s.headHub = headHub;
        s.headPod = headPod;
        s.board = seeded ? boardField(s.boardX, s.boardY) : new P(start.x, start.y, headOcto);
        s.match = match != null ? P.of(match) : (last != null && last.match != null ? last.match : start);
        s.wheel = wheel.pose();
        s.wheelHub = wheelHub.pose();
        s.wheelFused = wheelFused.pose();
        s.fusedSrc = vote.src();
        P[] ps = {s.board, s.wheel, s.wheelHub, s.wheelFused};
        double spread = 0;
        for (int i = 0; i < ps.length; i++) {
            for (int j = i + 1; j < ps.length; j++) {
                spread = Math.max(spread, Math.hypot(ps[i].x - ps[j].x, ps[i].y - ps[j].y));
            }
        }
        s.spreadMM = spread;
        s.spreadHeadRad = Math.max(headOcto, Math.max(headHub, headPod))
                - Math.min(headOcto, Math.min(headHub, headPod));
        s.intervalMs = intervalMs;
        s.readMs = readMs;
    }

    /** Start pose plus the board's motion since seeding, rotated by the constant heading offset
     *  between our frame and the board's (same trick as OctoQuadOdo.updateAll). */
    private P boardField(double boardX, double boardY) {
        double off = start.th - board0Th;
        double dx = boardX - board0X, dy = boardY - board0Y;
        double sin = Math.sin(off), cos = Math.cos(off);
        return new P(start.x + dx * cos - dy * sin, start.y + dy * cos + dx * sin, headOcto);
    }

    /** Someone else rewrote the match pose (Limelight rezero, ResetOdometryToPos). Logged only. */
    public synchronized void matchPoseChanged(Position newMatch) {
        if (closed) return;
        event("match_reset", P.of(newMatch), null);
    }

    /** Every estimator and heading to this pose; the next valid sample re-seeds. */
    public synchronized void reset(Position pose) {
        if (closed) return;
        setAll(P.of(pose));
        Snapshot s = new Snapshot();
        fill(s, null, null, null, 0, 0, null, Double.NaN, Double.NaN);
        snapshot = s;
        event("reset", start, null);
    }

    /**
     * A TRIAL or CHECK row: each pose's (x, y, th) minus truth, then each heading minus truth.th,
     * th wrapped. Indexed by E_*. Pass truth.th = NaN when the heading at the mark isn't known.
     */
    public synchronized double[] mark(String kind, Position truth) {
        Snapshot s = snapshot;
        P t = P.of(truth);
        double[] e = new double[18];
        P[] ps = {s.board, s.match, s.wheel, s.wheelHub, s.wheelFused};
        for (int i = 0; i < ps.length; i++) {
            e[3 * i] = ps[i].x - t.x;
            e[3 * i + 1] = ps[i].y - t.y;
            e[3 * i + 2] = MathFunctions.angleWrapRad(ps[i].th - t.th);
        }
        e[E_HEAD] = MathFunctions.angleWrapRad(s.headOcto - t.th);
        e[E_HEAD + 1] = MathFunctions.angleWrapRad(s.headHub - t.th);
        e[E_HEAD + 2] = MathFunctions.angleWrapRad(s.headPod - t.th);
        if (!closed) event(kind, t, e);
        return e;
    }

    private void event(String kind, P truth, double[] err) {
        Snapshot s = snapshot;
        sb.setLength(0);
        sb.append("E,").append(s.seq).append(',').append(System.nanoTime()).append(',').append(kind);
        sb.append(','); mm(sb, truth.x);
        sb.append(','); mm(sb, truth.y);
        sb.append(','); rad(sb, truth.th);
        for (int i = 0; i < 18; i++) {
            sb.append(',');
            if (err != null) {
                boolean angle = i >= E_HEAD || i % 3 == 2;
                if (angle) rad(sb, err[i]);
                else mm(sb, err[i]);
            }
        }
        writeLine(sb.toString());
        flush(); // events are rare and the ones you came for

        if (LOGCAT) {
            StringBuilder l = new StringBuilder(160);
            l.append("event=").append(kind).append(" seq=").append(s.seq);
            if (err == null) {
                l.append(" x=").append(r1(truth.x)).append(" y=").append(r1(truth.y))
                        .append(" th=").append(r2(Math.toDegrees(truth.th)));
            } else {
                String[] keys = {"b", "m", "w", "wh", "wf"};
                for (int i = 0; i < keys.length; i++) {
                    l.append(" e").append(keys[i]).append("x=").append(r1(err[3 * i]))
                            .append(" e").append(keys[i]).append("y=").append(r1(err[3 * i + 1]))
                            .append(" e").append(keys[i]).append("t=").append(r2(Math.toDegrees(err[3 * i + 2])));
                }
                l.append(" eho=").append(r2(Math.toDegrees(err[E_HEAD])))
                        .append(" ehh=").append(r2(Math.toDegrees(err[E_HEAD + 1])))
                        .append(" ehp=").append(r2(Math.toDegrees(err[E_HEAD + 2])));
            }
            Log.i(TAG, l.toString());
        }
    }

    /** Flush and close the file. Later calls to anything are no-ops. */
    public synchronized void close() {
        if (closed) return;
        closed = true;
        if (file != null) file.close();
    }

    public Snapshot getSnapshot() {
        return snapshot;
    }

    /** True when x, y and theta all agree within 1e-9. */
    public static boolean samePose(Position a, Position b) {
        return Math.abs(a.getX() - b.getX()) <= 1e-9 && Math.abs(a.getY() - b.getY()) <= 1e-9
                && Math.abs(a.getTheta() - b.getTheta()) <= 1e-9;
    }

    private void writeLine(String line) {
        if (testLines != null) testLines.add(line);
        if (file == null) return;
        file.writeLine(line);
        if (++rowsSinceFlush >= FLUSH_EVERY_ROWS) flush();
    }

    private void flush() {
        if (file == null) return;
        rowsSinceFlush = 0;
        try {
            file.flush();
        } catch (IOException e) {
            Log.e(TAG, "flush failed", e);
        }
    }

    static void appendTickRow(StringBuilder sb, Snapshot s) {
        sb.append("T,").append(s.seq).append(',').append(s.tNanos)
                .append(',').append(s.boardValid ? 1 : 0).append(',').append(s.hubValid ? 1 : 0)
                .append(',').append(s.rawX).append(',').append(s.rawY).append(',').append(s.rawX2);
        sb.append(','); rad(sb, s.octoH);
        sb.append(','); rad(sb, s.octoW);
        sb.append(','); rad(sb, s.hubYaw);
        sb.append(','); rad(sb, s.hubW);
        sb.append(','); mm(sb, s.boardX);
        sb.append(','); mm(sb, s.boardY);
        sb.append(','); rad(sb, s.headOcto);
        sb.append(','); rad(sb, s.headHub);
        sb.append(','); rad(sb, s.headPod);
        for (P p : new P[]{s.board, s.match, s.wheel, s.wheelHub, s.wheelFused}) {
            sb.append(','); mm(sb, p.x);
            sb.append(','); mm(sb, p.y);
            sb.append(','); rad(sb, p.th);
        }
        sb.append(',').append(s.fusedSrc);
        sb.append(','); mm(sb, s.intervalMs);
        sb.append(','); mm(sb, s.readMs);
    }

    private static String logcatTick(Snapshot s) {
        return "seq=" + s.seq
                + " ho=" + r2(Math.toDegrees(s.headOcto)) + " hh=" + r2(Math.toDegrees(s.headHub))
                + " hp=" + r2(Math.toDegrees(s.headPod))
                + " bx=" + r1(s.board.x) + " by=" + r1(s.board.y)
                + " mx=" + r1(s.match.x) + " my=" + r1(s.match.y)
                + " wx=" + r1(s.wheel.x) + " wy=" + r1(s.wheel.y)
                + " whx=" + r1(s.wheelHub.x) + " why=" + r1(s.wheelHub.y)
                + " wfx=" + r1(s.wheelFused.x) + " wfy=" + r1(s.wheelFused.y)
                + " src=" + s.fusedSrc + " sp=" + r1(s.spreadMM) + " dt=" + r1(s.intervalMs) + " rd=" + r1(s.readMs);
    }

    /** mm to 3 decimals, rad to 6; no String.format on the odometry thread. */
    private static void mm(StringBuilder sb, double v) {
        num(sb, v, 1e3);
    }

    private static void rad(StringBuilder sb, double v) {
        num(sb, v, 1e6);
    }

    private static void num(StringBuilder sb, double v, double scale) {
        if (Double.isNaN(v) || Double.isInfinite(v)) sb.append("NaN");
        else sb.append(Math.round(v * scale) / scale);
    }

    private static double r1(double v) {
        return Math.round(v * 10) / 10.0;
    }

    private static double r2(double v) {
        return Math.round(v * 100) / 100.0;
    }
}
