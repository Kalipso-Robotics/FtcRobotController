package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationFlow.Button;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.RobotFootprint;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Structured hand-pushed odometry test: pick a route, zero at START, push the robot to each taped mark
 * and press A. Each press grades the odometry pose (relative to START) against the mark. Pure Java, no
 * hardware: the OpMode feeds poses and buttons, shows {@link #screen()} and writes {@link #drainLog()}.
 *
 * <p>Frame: +X forward, +Y right, heading CW-positive (OctoConfig), all relative to the START pose.
 * Each route is a back-and-forth cycle of LEG_IN legs (24 in = 609.6 mm) that ends on START, repeated
 * (dpad L/R on the menu). Default: the robot chains every leg and stops only at the END, where the final
 * return to START is graded. Y on the menu switches to aligning at EVERY mark. The live pose is always shown.
 * Closure (return to START) cancels a wrong counts/mm, so straight legs also report a scale %.
 */
public final class OdometryPathFlow {

    public static final double MM_PER_IN = 25.4;
    public static final double POS_TOL_MM = 25.0;
    public static final double HDG_TOL_DEG = 2.0;
    /** Legs shorter than this (turns in place) get no scale %. */
    static final double MIN_SCALE_LEG_MM = 300;
    /** A press only counts with the robot at rest: below this speed and CalibrationMath.STILL_RAD_S. */
    public static final double STILL_MM_S = 15;

    public static final class Mark {
        final String hint;
        /** Where the robot should end up (for a wall mark: the contact pose, not the push target). */
        final double xIn, yIn, hdgDeg;
        /** 0 = free space; FRONT / SIDE = a SLAM contact, driven WALL_PUSH_MM past the wall and auto-recorded. */
        final char wall;
        Mark(String hint, double xIn, double yIn, double hdgDeg) { this(hint, xIn, yIn, hdgDeg, (char) 0); }
        Mark(String hint, double xIn, double yIn, double hdgDeg, char wall) {
            this.hint = hint; this.xIn = xIn; this.yIn = yIn; this.hdgDeg = hdgDeg; this.wall = wall;
        }
    }

    /** END: SLAM's last mark. Drives SLAM_BACK_MM off the wall, then the operator presses it flat at START + A. */
    static final char FRONT = 'F', SIDE = 'S', END = 'E';
    private static final Mark SLAM_END = new Mark("BACK out; then align on wall + A", 0, 0, 0, END);

    public static final class Route {
        public final String name, setup;
        /** One back-and-forth cycle; it ends on START, so it can repeat. */
        final List<Mark> cycle;
        /** SLAM: every leg chains and wall contacts record themselves; only the final closure is aligned by hand. */
        public final boolean slam;
        Route(String name, String setup, Mark... cycle) {
            this.name = name; this.setup = setup; this.cycle = Arrays.asList(cycle);
            boolean w = false;
            for (Mark m : cycle) w |= m.wall != 0;
            this.slam = w;
        }
    }

    private static Mark m(String hint, double x, double y, double h) { return new Mark(hint, x, y, h); }
    /** SLAM mark in mm along START +x (the wall normal); y stays 0. */
    private static Mark s(String hint, double xMm, double h) { return new Mark(hint, xMm / MM_PER_IN, 0, h); }
    private static Mark wall(String hint, char kind, double xMm, double h) {
        return new Mark(hint, xMm / MM_PER_IN, 0, h, kind);
    }

    /**
     * SLAM geometry. START = front pressed flat on a field wall, so the wall is at START +x.
     * A wall leg aims WALL_PUSH_MM past the contact: it can never arrive, so it ends as a stall
     * against the wall (kept above OdometryPathTest.ARRIVE_MM so a contact never reads as "arrived").
     * Raise WALL_PUSH_MM for a harder hit: pure pursuit power is about distance / 350 mm.
     */
    public static final double SLAM_BACK_MM = 50, WALL_PUSH_MM = 40;
    /** Back-off before turning: a turn sweeps hypot(252, 168.5) = 303 mm, the front is 252 mm out, so 51 mm + margin. */
    public static final double TURN_CLEAR_MM = 125;
    /**
     * Pose x when the LEFT side touches the same wall (heading 90): front reach minus half width,
     * assuming the pose is the body centre. Only plans the legs; side contacts are graded against
     * the first side contact, so an error here doesn't change the grades.
     */
    public static final double SIDE_CONTACT_MM = RobotFootprint.FRONT_MM - RobotFootprint.WIDTH_MM / 2;

    /**
     * TURN: this many full circles clockwise, then the same back counter-clockwise, in TURN_STEP_DEG legs.
     * Pure pursuit turns the short way, so a leg must stay under 180 to keep its direction.
     */
    public static final int TURN_CIRCLES = 3;
    static final int TURN_LEG_DEG = 120;

    private static Mark[] turnCycle() {
        int per = 360 / TURN_LEG_DEG, n = TURN_CIRCLES * per;
        Mark[] out = new Mark[2 * n];
        for (int i = 1; i <= n; i++) {
            int circle = (i - 1) / per + 1, part = (i - 1) % per + 1;
            String end = part == per ? ": START" : "";
            out[i - 1] = m(String.format(Locale.US, "CW  circle %d/%d  %d/%d%s", circle, TURN_CIRCLES, part, per, end),
                    0, 0, MathFunctions.angleWrapDeg(i * TURN_LEG_DEG));
            out[n + i - 1] = m(String.format(Locale.US, "CCW circle %d/%d  %d/%d%s", circle, TURN_CIRCLES, part, per, end),
                    0, 0, MathFunctions.angleWrapDeg(-i * TURN_LEG_DEG));
        }
        return out;
    }

    /** Leg length, inches. Every route goes out LEG_IN and comes back, so each cycle ends on START. */
    public static final double LEG_IN = 24;
    public static final int DEFAULT_REPEATS = 6, MAX_REPEATS = 50;
    /** DONE shows only the newest rows; the CSV has all of them. */
    static final int MAX_DONE_ROWS = 6;
    private static final double L = LEG_IN;

    public static final List<Route> ROUTES = Arrays.asList(
            new Route("FORWARD", "forward + back, heading 0",
                    m("FORWARD 24 in", L, 0, 0),
                    m("BACK to START", 0, 0, 0)),
            new Route("STRAFE", "strafe right + left, heading 0",
                    m("STRAFE RIGHT 24 in", 0, L, 0),
                    m("STRAFE LEFT to START", 0, 0, 0)),
            new Route("TURN", String.format(Locale.US, "%d x 360 CW, then %d x 360 CCW", TURN_CIRCLES, TURN_CIRCLES),
                    turnCycle()),
            new Route("BOX", "24 in square, turning on each leg",
                    m("FORWARD 24 + turn R 90", L, 0, 90),
                    m("leg 2 + turn R 90", L, L, 180),
                    m("leg 3 + turn R 90", 0, L, -90),
                    m("leg 4 + turn R 90: START", 0, 0, 0)),
            new Route("SLAM", "front flat on a wall; hits it 50 mm",
                    s("BACK 50 mm", -SLAM_BACK_MM, 0),
                    wall("SLAM front into wall", FRONT, 0, 0),
                    s("BACK 50 mm", -SLAM_BACK_MM, 0),
                    wall("SLAM front into wall", FRONT, 0, 0),
                    s("BACK 125 mm to clear the turn", -TURN_CLEAR_MM, 0),
                    s("turn RIGHT 90 (left side to wall)", -TURN_CLEAR_MM, 90),
                    s("STRAFE LEFT to 50 mm off wall", SIDE_CONTACT_MM - SLAM_BACK_MM, 90),
                    wall("SLAM left side into wall", SIDE, SIDE_CONTACT_MM, 90),
                    s("STRAFE RIGHT 50 mm", SIDE_CONTACT_MM - SLAM_BACK_MM, 90),
                    wall("SLAM left side into wall", SIDE, SIDE_CONTACT_MM, 90),
                    s("STRAFE RIGHT clear of wall", -TURN_CLEAR_MM, 90),
                    s("turn LEFT 90 (front to wall)", -TURN_CLEAR_MM, 0),
                    s("FORWARD to 50 mm off wall", -SLAM_BACK_MM, 0),
                    wall("SLAM front: back at START", FRONT, 0, 0)));

    /** One graded mark. Errors are measured - target, START frame, mm / deg. */
    public static final class Result {
        public final Mark mark;
        /** 1-based mark number in the run. */
        public final int n;
        public final double x, y, hdgDeg, ex, ey, eh;
        /** Measured / expected leg length - 1, or NaN for a short leg. */
        public final double scale;
        public final boolean pass;
        Result(Mark mark, int n, double x, double y, double hdgDeg, double scale) {
            this(mark, n, x, y, hdgDeg, mark.xIn * MM_PER_IN, mark.yIn * MM_PER_IN, mark.hdgDeg, scale);
        }
        /** Graded against an explicit target (mm, mm, deg). A wall contact passes ty = y: along the wall isn't known. */
        Result(Mark mark, int n, double x, double y, double hdgDeg, double tx, double ty, double th, double scale) {
            this.mark = mark; this.n = n; this.x = x; this.y = y; this.hdgDeg = hdgDeg;
            this.ex = x - tx;
            this.ey = y - ty;
            this.eh = MathFunctions.angleWrapDeg(hdgDeg - th);
            this.scale = scale;
            this.pass = Math.hypot(ex, ey) <= POS_TOL_MM && Math.abs(eh) <= HDG_TOL_DEG;
        }
        public double errMm() { return Math.hypot(ex, ey); }
    }

    /** DRIVING: the OpMode follows {@link #driveTarget()}; ALIGN: robot stopped, operator aligns + submits. */
    public enum State { MENU, READY, DRIVING, ALIGN, DONE }

    /** Odometry distance only counts moves of at least this (integer-mm board jitter at rest adds nothing). */
    static final double PATH_STEP_MM = 5, TURN_STEP_DEG = 0.5;
    /** Session results kept for the menu / DONE screens (the summary file keeps them all). */
    static final int HISTORY_SIZE = 20, HISTORY_SHOWN = 3;

    /** One finished run: planned vs odometry distance, and the closure error as a percent of distance. */
    public static final class Summary {
        public final String route;
        public final int repeats;
        /** END / EVERY (path routes), WALL (SLAM), FREE (CompareOdometryTest hand-driven lap). */
        public final String mode;
        public final double plannedMm, odoPathMm, plannedTurnDeg, odoTurnDeg, closureMm, closureHdgDeg;
        Summary(String route, int repeats, String mode, double plannedMm, double odoPathMm,
                double plannedTurnDeg, double odoTurnDeg, double closureMm, double closureHdgDeg) {
            this.route = route; this.repeats = repeats; this.mode = mode;
            this.plannedMm = plannedMm; this.odoPathMm = odoPathMm;
            this.plannedTurnDeg = plannedTurnDeg; this.odoTurnDeg = odoTurnDeg;
            this.closureMm = closureMm; this.closureHdgDeg = closureHdgDeg;
        }
        /**
         * A free-driven lap back to its start mark (no plan): odometry path and turn stand in for the
         * plan, so closure % = closure / distance driven.
         */
        public static Summary freeform(double pathMm, double turnedDeg, double closureMm, double closureHdgDeg) {
            return new Summary("FREEFORM", 1, "FREE", pathMm, pathMm, turnedDeg, turnedDeg, closureMm, closureHdgDeg);
        }
        /** Closure position error as % of planned distance; NaN when nothing translates (TURN). */
        public double closurePct() { return plannedMm > 0 ? 100 * closureMm / plannedMm : Double.NaN; }
        /** Odometry path length vs planned, %: includes the controller's wiggle and overshoot, not only odometry. */
        public double pathPct() { return plannedMm > 0 ? 100 * (odoPathMm / plannedMm - 1) : Double.NaN; }
        /** Closure heading error per 360 deg turned; NaN when nothing turns. */
        public double degPer360() { return plannedTurnDeg > 0 ? 360 * closureHdgDeg / plannedTurnDeg : Double.NaN; }

        public static final String CSV_HEADER = "route,repeats,mode,planned_mm,odo_path_mm,path_diff_pct,closure_mm,"
                + "closure_pct,planned_turn_deg,odo_turn_deg,closure_hdg_deg,hdg_deg_per_360";
        public String csv() {
            return String.format(Locale.US, "%s,%d,%s,%.1f,%.1f,%s,%.1f,%s,%.1f,%.1f,%.2f,%s", route, repeats,
                    mode, plannedMm, odoPathMm, f(pathPct(), "%.2f"), closureMm,
                    f(closurePct(), "%.3f"), plannedTurnDeg, odoTurnDeg, closureHdgDeg, f(degPer360(), "%.3f"));
        }
        /** Short line for the screens (<= 44 chars). */
        public String line() {
            String err = !Double.isNaN(closurePct()) ? String.format(Locale.US, "%.2f%%", closurePct())
                    : String.format(Locale.US, "%.2fd/360", degPer360());
            return String.format(Locale.US, "%-7s x%-2d %s %4.0fmm %+.1fd", route, repeats, err, closureMm, closureHdgDeg);
        }
        private static String f(double v, String fmt) { return Double.isNaN(v) ? "" : String.format(Locale.US, fmt, v); }
    }

    /** Survives OpMode restarts in one app session (a redeploy clears it; the summary file doesn't). */
    private static final List<Summary> HISTORY = new ArrayList<>();
    static void clearHistory() { HISTORY.clear(); }
    public static List<Summary> history() { return HISTORY; }

    private State state = State.MENU;
    private int routeIdx = 0, run = 0, legId = 0, repeats = DEFAULT_REPEATS;
    /** Index of the mark being driven / aligned (results may skip marks in end-only mode). */
    private int cur = 0;
    /** Default: drive every back-and-forth, align once at the end (Y on the menu: align at every mark). */
    private boolean endOnly = true;
    private final List<Result> results = new ArrayList<>();
    private final List<String> log = new ArrayList<>();
    private boolean poseOk = false, still = false;
    private double px, py, pth;       // latest pose, robot frame, mm / rad
    private double ox, oy, oth;       // START pose
    private String message = "";
    private double odoPathMm, odoTurnDeg, anchorX, anchorY, anchorTh;
    private final List<Summary> summaries = new ArrayList<>();

    public static final String LOG_HEADER =
            "run,route,mark,hint,tgt_x_mm,tgt_y_mm,tgt_hdg_deg,x_mm,y_mm,hdg_deg,err_x_mm,err_y_mm,err_mm,err_hdg_deg,scale_pct,pass";

    // ---------------------------------------------------------------- inputs

    /** Latest odometry pose (robot frame, mm, rad); ok = sensors healthy; still = robot at rest. */
    public void onPose(double x, double y, double thetaRad, boolean ok, boolean still) {
        poseOk = ok;
        this.still = ok && still;
        if (ok) { px = x; py = y; pth = thetaRad; }
        if (ok && state == State.DRIVING) { // driving only: hand alignment isn't distance the robot traveled
            double d = Math.hypot(x - anchorX, y - anchorY);
            if (d >= PATH_STEP_MM) { odoPathMm += d; anchorX = x; anchorY = y; }
            double dh = Math.abs(MathFunctions.angleWrapDeg(Math.toDegrees(thetaRad - anchorTh)));
            if (dh >= TURN_STEP_DEG) { odoTurnDeg += dh; anchorTh = thetaRad; }
        }
    }

    /** Planned path length (mm) and rotation (deg) of the whole run: every leg from START to the end. */
    public double[] planned() {
        double mm = 0, deg = 0, x = 0, y = 0, h = 0;
        for (Mark m : marks()) {
            mm += Math.hypot(m.xIn - x, m.yIn - y) * MM_PER_IN;
            deg += Math.abs(MathFunctions.angleWrapDeg(m.hdgDeg - h));
            x = m.xIn; y = m.yIn; h = m.hdgDeg;
        }
        return new double[]{mm, deg};
    }

    public double odoPathMm() { return odoPathMm; }
    public double odoTurnDeg() { return odoTurnDeg; }

    /** Why a press can't be taken right now, or null. */
    private String blocked() {
        if (!poseOk) return "no valid pose";
        if (!still) return "hold still";
        return null;
    }

    public void onButton(Button b) {
        State before = state;
        int curBefore = cur;
        handle(b);
        // every press, refused or not, so a run can be replayed from the CSV (no commas in the hint column)
        log.add(String.format(Locale.US, "%d,%s,%d,EVENT %s %s->%s %s,,,,,,,,,,,,", run, route().name, curBefore + 1,
                b, before, state, message.replace(',', ';')));
    }

    private void handle(Button b) {
        message = "";
        switch (state) {
            case MENU:
                if (b == Button.UP) routeIdx = (routeIdx + ROUTES.size() - 1) % ROUTES.size();
                if (b == Button.DOWN) routeIdx = (routeIdx + 1) % ROUTES.size();
                if (b == Button.LEFT) repeats = Math.max(1, repeats - (repeats > 10 ? 5 : 1));
                if (b == Button.RIGHT) repeats = Math.min(MAX_REPEATS, repeats + (repeats >= 10 ? 5 : 1));
                if (b == Button.Y) endOnly = !endOnly;
                if (b == Button.A) state = State.READY;
                break;
            case READY:
                if (b == Button.B) state = State.MENU;
                if (b == Button.A || b == Button.Y) zero();
                break;
            case DRIVING:
                if (b == Button.B || b == Button.Y) { logLeg("STOPPED"); state = State.ALIGN; message = "STOPPED: align by hand"; }
                break;
            case ALIGN:
                if (b == Button.A) {
                    if (route().slam && marks().get(cur).wall != END) message = "SLAM: B re-drive or Y re-zero";
                    else record(); // hand-aligned closure: graded x, y, heading vs START
                }
                if (b == Button.B) { startLeg(); message = "re-driving leg"; }
                if (b == Button.Y) zero(); // one press: new START right here, marks dropped, drives mark 1
                break;
            case DONE:
                if (b == Button.A || b == Button.Y) zero(); // repeat from where the robot sits
                if (b == Button.B) state = State.MENU;
                break;
        }
    }

    private void zero() {
        String why = blocked();
        if (why != null) { message = why + ": NOT zeroed"; return; }
        if (!results.isEmpty() && (state == State.ALIGN || state == State.DRIVING))
            log.add(String.format(Locale.US, "%d,%s,%d,RESTART,,,,,,,,,,,,", run, route().name, results.size()));
        ox = px; oy = py; oth = pth;
        results.clear();
        cur = 0;
        odoPathMm = 0; odoTurnDeg = 0;
        anchorX = px; anchorY = py; anchorTh = pth;
        run++;
        startLeg();
        log.add(String.format(Locale.US, "%d,%s,0,ZERO field %.1f %.1f %.2f,,,,,,,,,,,,",
                run, route().name, ox, oy, Math.toDegrees(oth)));
        message = "ZEROED (run " + run + ")";
    }

    /** Run finished on START: r is the final (closure) mark. Kept in HISTORY, the CSV and the summary file. */
    private void summarize(Result r) {
        double[] plan = planned();
        Summary sm = new Summary(route().name, repeats, route().slam ? "WALL" : endOnly ? "END" : "EVERY", plan[0], odoPathMm, plan[1], odoTurnDeg,
                r.errMm(), r.eh);
        HISTORY.add(sm);
        if (HISTORY.size() > HISTORY_SIZE) HISTORY.remove(0);
        summaries.add(sm);
        log.add(String.format(Locale.US, "%d,%s,%d,SUMMARY %s,,,,,,,,,,,,", run, route().name, cur,
                sm.csv().replace(',', ' ')));
    }

    /** Runs finished since the last drain, for the persistent summary file. */
    public List<Summary> drainSummaries() {
        List<Summary> out = new ArrayList<>(summaries);
        summaries.clear();
        return out;
    }

    private void startLeg() {
        legId++;
        state = State.DRIVING;
    }

    /** The OpMode's leg finished (arrived, timed out or failed): stop and let the operator align. */
    public void onDriveDone(boolean timedOut) { onDriveDone(timedOut, false); }

    /**
     * stalled: the robot stopped short of the target and stayed still (too little power to creep in).
     * End-only mode chains on after an arrival or a stall (the closure is graded after hand alignment,
     * so where a middle leg stops doesn't change the result); only a timeout stops the run.
     */
    public void onDriveDone(boolean timedOut, boolean stalled) {
        if (state != State.DRIVING) return;
        logLeg(timedOut ? "TIMEOUT" : stalled ? "STALL" : "ARRIVE");
        if (route().slam) { slamLegDone(timedOut, stalled); return; }
        if (endOnly && !timedOut && cur < marks().size() - 1) { cur++; startLeg(); return; } // chain on
        state = State.ALIGN;
        message = timedOut ? "drive TIMED OUT: align by hand" : stalled ? "STALLED short: align by hand"
                : "arrived: align onto mark";
    }

    /**
     * SLAM: a wall leg ends against the wall (stall, or settled) and records the contact; free legs chain.
     * A free leg that stalls or any leg that times out stops the run: chaining into a turn from short of
     * the back-off point would swing a corner into the wall.
     */
    private void slamLegDone(boolean timedOut, boolean stalled) {
        Mark mk = marks().get(cur);
        if (mk.wall == END) { // backed out (or stopped short): either way the operator aligns now
            state = State.ALIGN;
            message = "push flat on wall at START, A";
            return;
        }
        if (timedOut || (stalled && mk.wall == 0)) {
            state = State.ALIGN;
            message = (timedOut ? "TIMED OUT" : "STALLED short") + ": B re-drive";
            return;
        }
        if (mk.wall != 0) {
            if (!poseOk) { state = State.ALIGN; message = "no pose at contact: B re-drive"; return; }
            recordContact(mk);
        }
        cur++; // SLAM always ends on the END mark, so a contact is never the last mark
        startLeg();
    }

    /**
     * Grade a wall contact on the wall normal (START x) and heading only; the robot can slide along the
     * wall, so y is logged, not graded. Reference = the first contact of the same kind (pressing at START
     * and the footprint geometry are both unsure); the hint also gives x vs START / SIDE_CONTACT_MM.
     */
    private void recordContact(Mark mk) {
        double[] p = rel();
        Result ref = null;
        int k = 0;
        for (Result r : results) if (r.mark.wall == mk.wall) { if (ref == null) ref = r; k++; }
        double tx = ref == null ? p[0] : ref.x, th = ref == null ? p[2] : ref.hdgDeg;
        Result r = new Result(mk, cur + 1, p[0], p[1], p[2], tx, p[1], th, Double.NaN);
        results.add(r);
        String hint = String.format(Locale.US, "WALL %s %d vsGEOM %+.1f mm %+.2f deg", mk.wall == FRONT ? "FRONT" : "SIDE",
                k + 1, p[0] - mk.xIn * MM_PER_IN, MathFunctions.angleWrapDeg(p[2] - mk.hdgDeg));
        log.add(String.format(Locale.US, "%d,%s,%d,%s,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f,%.1f,%.1f,%.2f,,%s",
                run, route().name, cur + 1, hint, tx, p[1], th, p[0], p[1], p[2], r.ex, r.ey, r.errMm(), r.eh,
                r.pass ? "PASS" : "FAIL"));
    }

    /**
     * Where odometry says the robot is when a leg ends, vs the leg's target (START frame). This is the
     * controller's miss as odometry sees it, not ground truth: a big one means the leg stopped short;
     * a small one with the robot physically off the mark means odometry drift.
     */
    private void logLeg(String tag) {
        Mark mk = marks().get(cur);
        double tx = mk.xIn * MM_PER_IN, ty = mk.yIn * MM_PER_IN;
        double[] p = rel();
        log.add(String.format(Locale.US, "%d,%s,%d,%s %s,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f,%.1f,%.1f,%.2f,,",
                run, route().name, cur + 1, tag, mk.hint, tx, ty, mk.hdgDeg, p[0], p[1], p[2],
                p[0] - tx, p[1] - ty, Math.hypot(p[0] - tx, p[1] - ty), MathFunctions.angleWrapDeg(p[2] - mk.hdgDeg)));
    }

    /** Live pose relative to START, START frame (CW-positive rotation, same as Position): mm, mm, deg. */
    private double[] rel() {
        double dx = px - ox, dy = py - oy, c = Math.cos(oth), s = Math.sin(oth);
        return new double[]{c * dx + s * dy, -s * dx + c * dy, MathFunctions.angleWrapDeg(Math.toDegrees(pth - oth))};
    }

    private void record() {
        String why = blocked();
        if (why != null) { message = why + ": not recorded"; return; }
        double[] rel = rel();
        double x = rel[0], y = rel[1], h = rel[2];
        List<Mark> marks = marks();
        int i = cur;
        Mark mk = marks.get(i);
        double scale = Double.NaN;
        // scale over the stretch since the last graded mark (START if none): one leg in every-mark mode
        Result prev = results.isEmpty() ? null : results.get(results.size() - 1);
        double prevTx = prev == null ? 0 : prev.mark.xIn * MM_PER_IN, prevTy = prev == null ? 0 : prev.mark.yIn * MM_PER_IN;
        double prevX = prev == null ? 0 : prev.x, prevY = prev == null ? 0 : prev.y;
        double legExp = Math.hypot(mk.xIn * MM_PER_IN - prevTx, mk.yIn * MM_PER_IN - prevTy);
        if (legExp >= MIN_SCALE_LEG_MM) scale = Math.hypot(x - prevX, y - prevY) / legExp - 1;
        Result r = new Result(mk, i + 1, x, y, h, scale);
        results.add(r);
        log.add(String.format(Locale.US, "%d,%s,%d,%s,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f,%.1f,%.1f,%.2f,%s,%s",
                run, route().name, i + 1, mk.hint, mk.xIn * MM_PER_IN, mk.yIn * MM_PER_IN, mk.hdgDeg,
                x, y, h, r.ex, r.ey, r.errMm(), r.eh,
                Double.isNaN(scale) ? "" : String.format(Locale.US, "%.2f", 100 * scale), r.pass ? "PASS" : "FAIL"));
        cur++;
        if (cur == marks.size()) { state = State.DONE; summarize(r); }
        else startLeg();
    }

    // ---------------------------------------------------------------- outputs

    public State state() { return state; }
    public Route route() { return ROUTES.get(routeIdx); }
    public int repeats() { return repeats; }
    public boolean endOnly() { return endOnly; }
    /** Index of the mark being driven or aligned (0-based). */
    public int cur() { return cur; }
    /** Live pose relative to START {x mm, y mm, heading deg}, or null without a valid pose. */
    public double[] relPose() { return poseOk ? rel() : null; }

    /** The route's cycle, repeats times: the full list of marks for a run. */
    public List<Mark> marks() {
        List<Mark> out = new ArrayList<>();
        for (int i = 0; i < repeats; i++) out.addAll(route().cycle);
        if (route().slam) out.add(SLAM_END);
        return out;
    }
    public List<Result> results() { return results; }
    /** Changes every time a new leg must be driven (including a re-drive of the same mark). */
    public int legId() { return legId; }

    /** The current mark in FIELD coordinates {x mm, y mm, heading deg}: where the leg drives. */
    public double[] driveTarget() {
        Mark mk = marks().get(cur);
        double push = mk.wall == END ? -SLAM_BACK_MM / MM_PER_IN // back off so the operator can align
                : mk.wall != 0 ? WALL_PUSH_MM / MM_PER_IN : 0;    // through the wall (START +x)
        return toField(mk.xIn + push, mk.yIn, mk.hdgDeg);
    }

    /** START-frame target (in, in, deg) -> field (mm, mm, deg); same rotation as Position.toNewFrame. */
    private double[] toField(double xIn, double yIn, double hdgDeg) {
        double x = xIn * MM_PER_IN, y = yIn * MM_PER_IN, c = Math.cos(oth), s = Math.sin(oth);
        return new double[]{ox + c * x - s * y, oy + s * x + c * y,
                MathFunctions.angleWrapDeg(Math.toDegrees(oth) + hdgDeg)};
    }

    public List<String> drainLog() {
        List<String> out = new ArrayList<>(log);
        log.clear();
        return out;
    }

    /** One clean screen per state; nothing else is shown. */
    public List<String> screen() {
        List<String> l = new ArrayList<>();
        switch (state) {
            case MENU:
                l.add("ODOMETRY PATH TEST   pick a route");
                for (int i = 0; i < ROUTES.size(); i++) {
                    Route r = ROUTES.get(i);
                    l.add(String.format(Locale.US, "%s %-8s %d marks", i == routeIdx ? ">" : " ", r.name, r.cycle.size() * repeats + (r.slam ? 1 : 0)));
                }
                l.add("");
                l.add(route().setup);
                l.add(String.format(Locale.US, "back-and-forth x%d  (dpad L/R)", repeats));
                l.add(endOnly ? "align: END only, chains legs (Y)" : "align: EVERY mark (Y)");
                l.add("dpad up/down route   A select");
                history(l);
                break;
            case READY:
                l.add("ROUTE " + route().name + "  (run " + (run + 1) + ")");
                l.add(route().setup);
                for (int i = 0; i < route().cycle.size(); i++) l.add(String.format(Locale.US, "%d %s", i + 1, route().cycle.get(i).hint));
                l.add(String.format(Locale.US, "x%d = %d legs, ends on START", repeats, marks().size()));
                l.add(route().slam ? "backs out at END: align on wall, A"
                        : endOnly ? "align at END only" : "align at EVERY mark");
                l.add("");
                l.add(route().slam ? "Press front flat on the wall." : "Square robot at START (any spot).");
                l.add(poseOk ? String.format(Locale.US, "field x %.1f y %.1f mm %.1f deg", px, py, Math.toDegrees(pth)) : "field --");
                l.add(status());
                l.add("A zero + DRIVE (robot moves)  B menu");
                break;
            case DRIVING:
            case ALIGN: {
                boolean driving = state == State.DRIVING;
                Mark mk = marks().get(cur);
                l.add(String.format(Locale.US, "%s rep %d/%d mark %d/%d %s", route().name,
                        cur / route().cycle.size() + 1, repeats, cur + 1,
                        marks().size(), driving ? "DRIVE" : "ALIGN"));
                l.add(">> " + mk.hint);
                double tx = mk.xIn * MM_PER_IN, ty = mk.yIn * MM_PER_IN;
                l.add(String.format(Locale.US, "target x %7.1f y %7.1f mm %4.0f", tx, ty, mk.hdgDeg));
                if (poseOk) {
                    double[] p = rel();
                    l.add(String.format(Locale.US, "pose   x %7.1f y %7.1f mm %6.1f", p[0], p[1], p[2]));
                    l.add(String.format(Locale.US, "off    x %+7.1f y %+7.1f mm %+6.1f", p[0] - tx, p[1] - ty,
                            MathFunctions.angleWrapDeg(p[2] - mk.hdgDeg)));
                } else {
                    l.add("pose   --");
                    l.add("off    --");
                }
                l.add(String.format(Locale.US, "dist odo %.0f / plan %.0f mm", odoPathMm, planned()[0]));
                l.add("");
                if (!results.isEmpty()) {
                    l.add("last: " + row(results.get(results.size() - 1)));
                } else {
                    l.add("last: -");
                }
                if (driving) {
                    l.add("B/Y  STOP");
                } else if (route().slam && mk.wall != END) {
                    l.add("Clear the robot, then B.");
                    l.add(status());
                    l.add("B re-drive  Y re-zero");
                } else {
                    l.add(mk.wall == END ? "Push flat on wall at START, A." : "Push onto the mark, then A.");
                    l.add(status());
                    l.add("A submit  B re-drive  Y re-zero");
                }
                break;
            }
            case DONE: {
                int passed = 0;
                double worst = 0;
                for (Result r : results) { if (r.pass) passed++; worst = Math.max(worst, r.errMm()); }
                Result last = results.get(results.size() - 1);
                l.add(String.format(Locale.US, "%s %s  %d/%d marks pass", route().name,
                        passed == results.size() ? "PASS" : "FAIL", passed, results.size()));
                l.add(" # err mm   hdg    scale");
                int from = Math.max(0, results.size() - MAX_DONE_ROWS);
                if (from > 0) l.add(String.format(Locale.US, "   (%d earlier rows in CSV)", from));
                for (int i = from; i < results.size(); i++) l.add(String.format(Locale.US, "%2d %s", results.get(i).n, row(results.get(i))));
                l.add(String.format(Locale.US, "closure %.0f mm  %.1f deg  worst %.0f mm", last.errMm(), last.eh, worst));
                l.add(String.format(Locale.US, "tol %.0f mm / %.0f deg", POS_TOL_MM, HDG_TOL_DEG));
                if (route().slam) for (char kind : new char[]{FRONT, SIDE}) {
                    int hits = 0;
                    double maxX = 0, maxH = 0;
                    for (Result r : results) if (r.mark.wall == kind) {
                        hits++; maxX = Math.max(maxX, Math.abs(r.ex)); maxH = Math.max(maxH, Math.abs(r.eh));
                    }
                    l.add(String.format(Locale.US, "%s %d hits  max %.1f mm %.2f deg",
                            kind == FRONT ? "front" : "side ", hits, maxX, maxH));
                }
                Summary sm = HISTORY.get(HISTORY.size() - 1);
                l.add(String.format(Locale.US, "dist plan %.0f mm  odo %.0f mm", sm.plannedMm, sm.odoPathMm));
                if (!Double.isNaN(sm.closurePct()))
                    l.add(String.format(Locale.US, "ERROR %.2f%% of distance", sm.closurePct()));
                if (sm.plannedTurnDeg > 0)
                    l.add(String.format(Locale.US, "HEADING %.2f deg per 360 turned", sm.degPer360()));
                history(l);
                l.add("A/Y re-zero + drive again  B menu");
                break;
            }
        }
        if (!message.isEmpty()) l.add("! " + message);
        return l;
    }

    /** This session's last few runs, newest last. */
    private static void history(List<String> l) {
        if (HISTORY.isEmpty()) return;
        l.add("history:");
        for (int i = Math.max(0, HISTORY.size() - HISTORY_SHOWN); i < HISTORY.size(); i++) l.add(" " + HISTORY.get(i).line());
    }

    private String status() {
        return !poseOk ? "NO VALID POSE" : still ? "ready: at rest" : "moving... hold still";
    }

    private static String row(Result r) {
        return String.format(Locale.US, "%5.0f %+5.1f %7s %s", r.errMm(), r.eh,
                Double.isNaN(r.scale) ? "-" : String.format(Locale.US, "%+.1f%%", 100 * r.scale), r.pass ? "ok" : "X");
    }

}
