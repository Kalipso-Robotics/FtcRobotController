package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationFlow.Button;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryPathFlow.Result;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryPathFlow.Route;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryPathFlow.State;
import org.junit.Before;
import org.junit.Test;

import java.util.List;

public class OdometryPathFlowTest {

    private static final double MM = OdometryPathFlow.MM_PER_IN;

    @Before
    public void freshHistory() { OdometryPathFlow.clearHistory(); } // static: survives OpMode restarts

    /** Choose a route, switch to align-at-EVERY-mark, zero at the given field pose: the first leg drives. */
    private static OdometryPathFlow start(String name, double x0, double y0, double th0) {
        OdometryPathFlow f = new OdometryPathFlow();
        while (!f.route().name.equals(name)) f.onButton(Button.DOWN);
        f.onButton(Button.Y);
        assertFalse(f.endOnly());
        f.onButton(Button.A);
        f.onPose(x0, y0, th0, true, true);
        f.onButton(Button.A);
        assertEquals(State.DRIVING, f.state());
        return f;
    }

    /** Leg arrives; operator aligns onto the START-frame target (scaled translation) and submits. */
    private static void at(OdometryPathFlow f, double x0, double y0, double th0,
                           double xIn, double yIn, double hdgDeg, double scale) {
        f.onDriveDone(false);
        assertEquals(State.ALIGN, f.state());
        double x = xIn * MM * scale, y = yIn * MM * scale, c = Math.cos(th0), s = Math.sin(th0);
        f.onPose(x0 + c * x - s * y, y0 + s * x + c * y, th0 + Math.toRadians(hdgDeg), true, true);
        f.onButton(Button.A);
    }

    private static String screen(OdometryPathFlow f) { return String.join("\n", f.screen()); }

    @Test
    public void perfectBoxFromRotatedStartPassesEveryMark() {
        double x0 = 500, y0 = -300, th0 = Math.toRadians(30);
        OdometryPathFlow f = start("BOX", x0, y0, th0);
        Route r = f.route();
        for (OdometryPathFlow.Mark m : f.marks()) at(f, x0, y0, th0, m.xIn, m.yIn, m.hdgDeg, 1);
        assertEquals(State.DONE, f.state());
        for (Result res : f.results()) {
            assertTrue(res.pass);
            assertEquals(0, res.errMm(), 1e-6);
            assertEquals(0, res.eh, 1e-6);
            if (!Double.isNaN(res.scale)) assertEquals(0, res.scale, 1e-9);
        }
        int cols = OdometryPathFlow.LOG_HEADER.split(",", -1).length;
        List<String> all = f.drainLog();
        List<String> rows = new java.util.ArrayList<>();
        for (String row : all) if (!row.contains(",EVENT ")) rows.add(row);
        assertEquals(2 * f.marks().size() + 2, rows.size()); // ZERO + ARRIVE and graded row per mark + SUMMARY
        assertTrue(rows.get(rows.size() - 1).contains(",SUMMARY BOX "));
        assertTrue(rows.get(1).contains("ARRIVE"));
        for (String row : all) assertEquals(row, cols, row.split(",", -1).length);
        for (String row : rows) assertEquals(row, cols, row.split(",", -1).length);
    }

    @Test
    public void driveTargetIsMarkInFieldFrameFromRotatedStart() {
        double x0 = 100, y0 = 200;
        OdometryPathFlow f = start("FORWARD", x0, y0, Math.toRadians(90)); // facing +Y (right)
        double[] t = f.driveTarget();
        assertEquals(x0, t[0], 1e-6);              // forward = field +Y here
        assertEquals(y0 + OdometryPathFlow.LEG_IN * MM, t[1], 1e-6);
        assertEquals(90, t[2], 1e-9);
    }

    @Test
    public void everyCycleIsShortLegsAndEndsOnStart() {
        double L = OdometryPathFlow.LEG_IN;
        for (Route r : OdometryPathFlow.ROUTES) {
            if (r.slam) continue; // mm wall legs; slamCycleEndsOnStartAndClearsTheTurn covers it
            double px = 0, py = 0;
            for (OdometryPathFlow.Mark m : r.cycle) {
                double leg = Math.hypot(m.xIn - px, m.yIn - py);
                assertTrue(r.name + " leg " + leg, leg == 0 || leg == L);
                assertTrue(r.name, m.xIn >= 0 && m.xIn <= L && m.yIn >= 0 && m.yIn <= L);
                px = m.xIn; py = m.yIn;
            }
            OdometryPathFlow.Mark last = r.cycle.get(r.cycle.size() - 1);
            assertEquals(r.name, 0, Math.hypot(last.xIn, last.yIn), 0);
            assertEquals(r.name, 0, last.hdgDeg, 0);
        }
    }

    @Test
    public void repeatsDefaultThreeAndAdjustOnMenu() {
        OdometryPathFlow f = new OdometryPathFlow();
        assertEquals(6, f.repeats());
        assertEquals(12, f.marks().size()); // FORWARD: out + back, x6
        f.onButton(Button.RIGHT);
        assertEquals(7, f.repeats());
        for (int i = 0; i < 20; i++) f.onButton(Button.LEFT);
        assertEquals(1, f.repeats());
        for (int i = 0; i < 20; i++) f.onButton(Button.RIGHT);
        assertEquals(OdometryPathFlow.MAX_REPEATS, f.repeats());
    }

    @Test
    public void runGoesThroughAllRepeatsThenDone() {
        OdometryPathFlow f = start("FORWARD", 0, 0, 0);
        double L = OdometryPathFlow.LEG_IN;
        for (int rep = 0; rep < 6; rep++) {
            assertTrue(screen(f).contains("rep " + (rep + 1) + "/6"));
            at(f, 0, 0, 0, L, 0, 0, 1);
            at(f, 0, 0, 0, 0, 0, 0, 1);
        }
        assertEquals(State.DONE, f.state());
        assertEquals(12, f.results().size());
    }

    @Test
    public void submitStartsNextLegAndLegIdChanges() {
        OdometryPathFlow f = start("FORWARD", 0, 0, 0);
        int leg1 = f.legId();
        at(f, 0, 0, 0, OdometryPathFlow.LEG_IN, 0, 0, 1);
        assertEquals(State.DRIVING, f.state());
        assertNotEquals(leg1, f.legId());
    }

    @Test
    public void aIsIgnoredWhileDriving() {
        OdometryPathFlow f = start("FORWARD", 0, 0, 0);
        f.onButton(Button.A);
        assertEquals(State.DRIVING, f.state());
        assertEquals(0, f.results().size());
    }

    @Test
    public void bStopsDrivingAndBReDrivesFromAlign() {
        OdometryPathFlow f = start("FORWARD", 0, 0, 0);
        f.onButton(Button.B);
        assertEquals(State.ALIGN, f.state());
        assertTrue(screen(f).contains("STOPPED"));
        int before = f.legId();
        f.onButton(Button.B);
        assertEquals(State.DRIVING, f.state());
        assertNotEquals(before, f.legId());
        assertEquals(0, f.results().size());
    }

    @Test
    public void timeoutSaysSo() {
        OdometryPathFlow f = start("FORWARD", 0, 0, 0);
        f.onDriveDone(true);
        assertEquals(State.ALIGN, f.state());
        assertTrue(screen(f).contains("TIMED OUT"));
    }

    @Test
    public void scaleErrorShowsOnLegButCancelsAtClosure() {
        OdometryPathFlow f = start("FORWARD", 0, 0, 0);
        at(f, 0, 0, 0, OdometryPathFlow.LEG_IN, 0, 0, 1.02);
        at(f, 0, 0, 0, 0, 0, 0, 1.02);
        Result out = f.results().get(0), home = f.results().get(1);
        assertEquals(0.02, out.scale, 1e-9);
        assertEquals(0.02, home.scale, 1e-9);
        assertEquals(0, home.errMm(), 1e-9); // closure blind to scale: why legs report it
    }

    @Test
    public void headingErrorFailsTurnMark() {
        OdometryPathFlow f = start("TURN", 0, 0, 0);
        at(f, 0, 0, 0, 0, 0, 123, 1);
        Result r = f.results().get(0);
        assertEquals(3, r.eh, 1e-9);
        assertFalse(r.pass);
        assertTrue(Double.isNaN(r.scale)); // turn in place: no leg
    }

    @Test
    public void wrapAcross180IsSmallError() {
        OdometryPathFlow f = start("BOX", 0, 0, 0);
        double L = OdometryPathFlow.LEG_IN;
        at(f, 0, 0, 0, L, 0, 90, 1);
        at(f, 0, 0, 0, L, L, -179, 1); // target 180
        assertEquals(1, f.results().get(1).eh, 1e-9);
    }

    @Test
    public void invalidOrMovingPoseDoesNotSubmit() {
        OdometryPathFlow f = start("FORWARD", 0, 0, 0);
        f.onDriveDone(false);
        f.onPose(0, 0, 0, false, false);
        f.onButton(Button.A);
        assertEquals(0, f.results().size());
        assertTrue(screen(f).contains("no valid pose"));
        f.onPose(OdometryPathFlow.LEG_IN * MM, 0, 0, true, false);
        f.onButton(Button.A);
        assertEquals(0, f.results().size());
        assertTrue(screen(f).contains("hold still"));
        f.onPose(OdometryPathFlow.LEG_IN * MM, 0, 0, true, true);
        f.onButton(Button.A);
        assertEquals(1, f.results().size());
    }

    @Test
    public void yReZeroesHereFromAlign() {
        OdometryPathFlow f = start("FORWARD", 0, 0, 0);
        at(f, 0, 0, 0, OdometryPathFlow.LEG_IN, 0, 0, 1);
        f.onDriveDone(false);
        f.onPose(1000, 200, 0.5, true, true); // robot re-squared somewhere else
        f.onButton(Button.Y);                 // one press re-zeroes in place and drives mark 1
        assertEquals(State.DRIVING, f.state());
        assertEquals(0, f.results().size());
        assertTrue(screen(f).contains("x     0.0 y     0.0 mm    0.0"));
        at(f, 1000, 200, 0.5, OdometryPathFlow.LEG_IN, 0, 0, 1);
        assertTrue(f.results().get(0).pass);
        assertTrue(f.drainLog().stream().anyMatch(x -> x.contains("RESTART")));
    }

    @Test
    public void reZeroWhileMovingIsRefusedAndSaysSo() {
        OdometryPathFlow f = start("FORWARD", 0, 0, 0);
        f.onDriveDone(false);
        f.onPose(300, 0, 0, true, false);
        f.onButton(Button.Y);
        assertEquals(State.ALIGN, f.state());
        assertTrue(screen(f).contains("NOT zeroed"));
        f.onPose(OdometryPathFlow.LEG_IN * MM, 0, 0, true, true);
        f.onButton(Button.A); // origin is still the first zero
        assertTrue(f.results().get(0).pass);
    }

    @Test
    public void doneYReZeroesAndDrivesAgain() {
        OdometryPathFlow f = start("FORWARD", 0, 0, 0);
        for (OdometryPathFlow.Mark m : f.marks()) at(f, 0, 0, 0, m.xIn, m.yIn, m.hdgDeg, 1);
        assertEquals(State.DONE, f.state());
        f.onButton(Button.Y);
        assertEquals(State.DRIVING, f.state());
        assertEquals(0, f.results().size());
    }

    @Test
    public void screensFitDriverStation() {
        for (Route r : OdometryPathFlow.ROUTES) {
            if (r.slam) continue; // no hand submit; slamScreensFitDriverStation covers it
            OdometryPathFlow f = start(r.name, 0, 0, 0);
            for (OdometryPathFlow.Mark m : f.marks()) {
                for (String line : f.screen()) assertTrue(line, line.length() <= 44);
                f.onDriveDone(true);
                for (String line : f.screen()) assertTrue(line, line.length() <= 44);
                f.onPose((m.xIn + 1) * MM, m.yIn * MM, Math.toRadians(m.hdgDeg + 5), true, true);
                f.onButton(Button.A);
            }
            for (String line : f.screen()) assertTrue(line, line.length() <= 44);
            f.onButton(Button.B);
            f.onButton(Button.A); // READY screen
            for (String line : f.screen()) assertTrue(line, line.length() <= 44);
        }
    }

    /** Menu: choose route, set repeats, toggle end-only, then zero at (0,0,0). */
    private static OdometryPathFlow startEndOnly(String name, int repeats) {
        OdometryPathFlow f = new OdometryPathFlow();
        while (!f.route().name.equals(name)) f.onButton(Button.DOWN);
        while (f.repeats() < repeats) f.onButton(Button.RIGHT);
        while (f.repeats() > repeats) f.onButton(Button.LEFT);
        assertEquals(repeats, f.repeats());
        assertTrue(f.endOnly()); // the default
        f.onButton(Button.A);
        f.onPose(0, 0, 0, true, true);
        f.onButton(Button.A);
        assertEquals(State.DRIVING, f.state());
        return f;
    }

    @Test
    public void endOnlyChainsEveryLegAndGradesOnlyTheReturn() {
        OdometryPathFlow f = startEndOnly("FORWARD", 20);
        int legs = f.marks().size();
        assertEquals(40, legs);
        int lastLeg = f.legId();
        for (int i = 0; i < legs - 1; i++) {
            f.onDriveDone(false);
            assertEquals(State.DRIVING, f.state());   // no stop between legs
            assertNotEquals(lastLeg, f.legId());       // OpMode builds a fresh path
            lastLeg = f.legId();
        }
        f.onDriveDone(false);
        assertEquals(State.ALIGN, f.state());          // only the final return to START stops
        assertTrue(screen(f).contains("mark 40/40"));
        f.onPose(3, -4, Math.toRadians(0.5), true, true);
        f.onButton(Button.A);
        assertEquals(State.DONE, f.state());
        assertEquals(1, f.results().size());
        Result r = f.results().get(0);
        assertEquals(40, r.n);
        assertEquals(5, r.errMm(), 1e-9);
        assertTrue(Double.isNaN(r.scale));              // closure: no leg length to scale
    }

    @Test
    public void endOnlyTimeoutStopsForAlignAndThenChainsOn() {
        OdometryPathFlow f = startEndOnly("FORWARD", 3);
        f.onDriveDone(true);
        assertEquals(State.ALIGN, f.state());
        assertTrue(screen(f).contains("TIMED OUT"));
        f.onButton(Button.B);                          // re-drive the same leg
        assertEquals(State.DRIVING, f.state());
        assertTrue(screen(f).contains("mark 1/6"));
    }

    @Test
    public void repeatsStepByFiveAboveTen() {
        OdometryPathFlow f = new OdometryPathFlow();
        while (f.repeats() < 10) f.onButton(Button.RIGHT);
        f.onButton(Button.RIGHT);
        assertEquals(15, f.repeats());
        f.onButton(Button.LEFT);
        assertEquals(10, f.repeats());
        f.onButton(Button.LEFT);
        assertEquals(9, f.repeats());
    }

    @Test
    public void longRunDoneScreenIsCapped() {
        OdometryPathFlow f = new OdometryPathFlow();
        while (f.repeats() < 50) f.onButton(Button.RIGHT);
        f.onButton(Button.Y); // align at every mark
        f.onButton(Button.A);
        f.onPose(0, 0, 0, true, true);
        f.onButton(Button.A);
        for (OdometryPathFlow.Mark m : f.marks()) at(f, 0, 0, 0, m.xIn, m.yIn, m.hdgDeg, 1);
        assertEquals(State.DONE, f.state());
        assertEquals(100, f.results().size());
        List<String> lines = f.screen();
        assertTrue(lines.size() <= 22);
        assertTrue(String.join("\n", lines).contains("94 earlier rows in CSV"));
        for (String line : lines) assertTrue(line, line.length() <= 44);
    }

    @Test
    public void everyLegEndIsLoggedWithOdometryMiss() {
        OdometryPathFlow f = startEndOnly("FORWARD", 6);
        f.drainLog();
        f.onPose(600, 5, 0, true, true);   // leg 1 ends 9.6 mm short of 609.6
        f.onDriveDone(false);
        f.onButton(Button.B);              // leg 2 stopped by the operator
        List<String> rows = new java.util.ArrayList<>();
        for (String row : f.drainLog()) if (!row.contains(",EVENT ")) rows.add(row);
        assertEquals(2, rows.size());
        assertTrue(rows.get(0).startsWith("1,FORWARD,1,ARRIVE "));
        assertTrue(rows.get(0), rows.get(0).contains(",-9.6,5.0,"));
        assertTrue(rows.get(1).startsWith("1,FORWARD,2,STOPPED "));
        int cols = OdometryPathFlow.LOG_HEADER.split(",", -1).length;
        for (String row : rows) assertEquals(row, cols, row.split(",", -1).length);
    }

    @Test
    public void defaultRunDrivesOutAndBackWithoutStopping() {
        OdometryPathFlow f = new OdometryPathFlow();            // FORWARD, x6, end-only: no menu changes
        f.onButton(Button.A);
        f.onPose(0, 0, 0, true, true);
        f.onButton(Button.A);
        double L = OdometryPathFlow.LEG_IN * MM;
        for (int i = 0; i < 11; i++) {
            double[] t = f.driveTarget();
            assertEquals(i % 2 == 0 ? L : 0, t[0], 1e-6);       // out, back, out, back ...
            f.onDriveDone(false);
            assertEquals(State.DRIVING, f.state());
        }
        assertEquals(0, f.driveTarget()[0], 1e-6);             // 12th leg: back to START
        f.onDriveDone(false);
        assertEquals(State.ALIGN, f.state());
    }

    @Test
    public void refusedPressIsLoggedAsEvent() {
        OdometryPathFlow f = start("FORWARD", 0, 0, 0);
        f.onDriveDone(false);
        f.drainLog();
        f.onPose(OdometryPathFlow.LEG_IN * MM, 0, 0, true, false);
        f.onButton(Button.A);
        List<String> rows = f.drainLog();
        assertEquals(1, rows.size());
        assertTrue(rows.get(0), rows.get(0).contains("EVENT A ALIGN->ALIGN hold still: not recorded"));
    }

    /** Drive one leg in end-only mode: walk the pose from where it is to the target in 10 steps, then arrive. */
    private static void driveLeg(OdometryPathFlow f) {
        double[] t = f.driveTarget();
        double[] from = f.relPose();
        for (int k = 1; k <= 10; k++) {
            double x = from[0] + (t[0] - from[0]) * k / 10, y = from[1] + (t[1] - from[1]) * k / 10;
            double h = from[2] + MathDeg.wrap(t[2] - from[2]) * k / 10;
            f.onPose(x, y, Math.toRadians(h), true, k == 10);
        }
        f.onDriveDone(false);
    }

    private static final class MathDeg {
        static double wrap(double d) { return org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions.angleWrapDeg(d); }
    }

    @Test
    public void forwardRunTracksDistanceAndPercentError() {
        OdometryPathFlow f = startEndOnly("FORWARD", 6);
        double[] plan = f.planned();
        assertEquals(12 * 24 * MM, plan[0], 1e-6);     // 7315.2 mm
        assertEquals(0, plan[1], 1e-9);
        for (int i = 0; i < 12; i++) driveLeg(f);
        assertEquals(State.ALIGN, f.state());
        assertEquals(12 * 24 * MM, f.odoPathMm(), 1e-6); // odometry path matches the legs driven
        f.onPose(3, 4, 0, true, true);                  // operator: robot is on START, odometry says (3,4)
        f.onButton(Button.A);
        assertEquals(State.DONE, f.state());
        OdometryPathFlow.Summary sm = OdometryPathFlow.history().get(0);
        assertEquals(5, sm.closureMm, 1e-9);
        assertEquals(100 * 5 / (12 * 24 * MM), sm.closurePct(), 1e-9); // 0.068 %
        assertEquals(0, sm.pathPct(), 1e-9);
        assertTrue(Double.isNaN(sm.degPer360()));
        String sc = screen(f);
        assertTrue(sc, sc.contains("ERROR 0.07% of distance"));
        assertTrue(sc, sc.contains("dist plan 7315 mm  odo 7315 mm"));
        assertTrue(sc, sc.contains("history:"));
        assertEquals(1, f.drainSummaries().size());
        assertTrue(f.drainLog().stream().anyMatch(x -> x.contains(",SUMMARY FORWARD 6 END 7315.2 7315.2 ")));
    }

    @Test
    public void turnRunReportsHeadingErrorPer360() {
        OdometryPathFlow f = startEndOnly("TURN", 1);
        double turned = 2 * 360.0 * OdometryPathFlow.TURN_CIRCLES; // circles CW + the same CCW
        assertEquals(0, f.planned()[0], 1e-9);
        assertEquals(turned, f.planned()[1], 1e-9);
        for (int i = 0; i < f.marks().size(); i++) driveLeg(f);
        assertEquals(turned, f.odoTurnDeg(), 1e-6);
        f.onPose(0, 0, Math.toRadians(turned / 720), true, true); // 0.5 deg per 360
        f.onButton(Button.A);
        OdometryPathFlow.Summary sm = OdometryPathFlow.history().get(0);
        assertEquals(0.5, sm.degPer360(), 1e-9);
        assertTrue(Double.isNaN(sm.closurePct()));
        assertTrue(screen(f).contains("HEADING 0.50 deg per 360 turned"));
        for (String line : f.screen()) assertTrue(line, line.length() <= 44);
    }

    @Test
    public void jitterAtRestAndHandAlignAddNoDistance() {
        OdometryPathFlow f = startEndOnly("FORWARD", 1);
        for (int i = 0; i < 200; i++) f.onPose(i % 2, (i + 1) % 2, 0, true, true); // +-1 mm board jitter
        assertEquals(0, f.odoPathMm(), 0);
        f.onDriveDone(true);                            // timeout -> ALIGN
        f.onPose(500, 0, 0, true, false);               // operator pushes by hand
        assertEquals(0, f.odoPathMm(), 0);
    }

    @Test
    public void historyKeepsRunsAcrossFlowsNewestLast() {
        for (int run = 0; run < 2; run++) {
            OdometryPathFlow f = startEndOnly("FORWARD", 1);
            driveLeg(f);
            driveLeg(f);
            f.onPose(0, 10 * (run + 1), 0, true, true);
            f.onButton(Button.A);
        }
        assertEquals(2, OdometryPathFlow.history().size());
        assertEquals(20, OdometryPathFlow.history().get(1).closureMm, 1e-9);
        OdometryPathFlow menu = new OdometryPathFlow();
        String sc = screen(menu);
        assertTrue(sc, sc.contains("history:"));
        assertTrue(sc, sc.contains("FORWARD x1 "));
        for (String line : menu.screen()) assertTrue(line, line.length() <= 44);
    }

    @Test
    public void stallChainsOnInEndOnlyButTimeoutStops() {
        OdometryPathFlow f = startEndOnly("STRAFE", 6);
        f.drainLog();
        f.onPose(0, 661, 0, true, true);          // 18:44 run: stuck 51 mm past the strafe target
        f.onDriveDone(false, true);
        assertEquals(State.DRIVING, f.state());   // chains on to leg 2
        assertTrue(f.drainLog().get(0).startsWith("1,STRAFE,1,STALL "));
        f.onDriveDone(true);
        assertEquals(State.ALIGN, f.state());     // a timeout still stops for the operator
        assertTrue(screen(f).contains("TIMED OUT"));
    }

    @Test
    public void stallStopsForAlignInEveryMarkMode() {
        OdometryPathFlow f = start("STRAFE", 0, 0, 0);
        f.onDriveDone(false, true);
        assertEquals(State.ALIGN, f.state());
        assertTrue(screen(f).contains("STALLED short"));
    }

    // ---------------------------------------------------------------- SLAM

    private static final double PUSH = OdometryPathFlow.WALL_PUSH_MM;

    /** SLAM x1 zeroed at (0,0,0); everyMark toggles Y on the menu (SLAM must ignore it). */
    private static OdometryPathFlow startSlam(boolean everyMark) {
        OdometryPathFlow f = new OdometryPathFlow();
        while (!f.route().name.equals("SLAM")) f.onButton(Button.DOWN);
        while (f.repeats() > 1) f.onButton(Button.LEFT);
        if (everyMark) f.onButton(Button.Y);
        f.onButton(Button.A);
        f.onPose(0, 0, 0, true, true);
        f.onButton(Button.A);
        assertEquals(State.DRIVING, f.state());
        return f;
    }

    /**
     * Drive every leg: free legs arrive on target; wall legs stall at contact + dx(k), sliding along the wall.
     * Ends backed off the wall in ALIGN, waiting for the operator.
     */
    private static void runSlam(OdometryPathFlow f, double[] frontDx, double[] sideDx) {
        int fi = 0, si = 0, n = f.marks().size() - 1; // all but the END back-out
        for (int i = 0; i < n; i++) {
            OdometryPathFlow.Mark m = f.marks().get(f.cur());
            double[] t = f.driveTarget();
            double x = m.xIn * MM, h = m.hdgDeg;
            if (m.wall != 0) {
                assertEquals("wall leg aims past the wall", x + PUSH, t[0], 1e-9);
                x += m.wall == OdometryPathFlow.FRONT ? frontDx[fi++] : sideDx[si++];
                h += 0.3;
            } else {
                assertEquals(x, t[0], 1e-9);
            }
            f.onPose(x, 17.0 * i, Math.toRadians(h), true, true); // y slides: never graded
            f.onDriveDone(false, m.wall != 0);
        }
        assertEquals(n, f.cur());
        assertEquals("backs out before the hand alignment", -OdometryPathFlow.SLAM_BACK_MM, f.driveTarget()[0], 1e-9);
        f.onPose(-OdometryPathFlow.SLAM_BACK_MM, 0, 0, true, true);
        f.onDriveDone(false, false);
        assertEquals(State.ALIGN, f.state());
    }

    @Test
    public void turnIsFullCircleEachWayInNinetyDegreeLegs() {
        Route turn = OdometryPathFlow.ROUTES.get(2);
        assertEquals("TURN", turn.name);
        int n = turn.cycle.size(), half = n / 2;
        assertEquals(2 * OdometryPathFlow.TURN_CIRCLES * 3, n); // 120 deg legs
        double h = 0, cw = 0;
        for (int i = 0; i < n; i++) {
            double hdg = turn.cycle.get(i).hdgDeg;
            double d = org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions.angleWrapDeg(hdg - h);
            assertEquals("leg " + (i + 1) + ": all CW, then all CCW", i < half ? 120 : -120, d, 1e-9);
            if (i < half) cw += d;
            h = hdg;
            if ((i + 1) % 3 == 0) assertEquals("full circle ends on START heading", 0, hdg, 1e-9);
        }
        assertEquals(360.0 * OdometryPathFlow.TURN_CIRCLES, cw, 1e-9);
    }

    @Test
    public void slamCycleEndsOnStartAndClearsTheTurn() {
        Route slam = OdometryPathFlow.ROUTES.get(OdometryPathFlow.ROUTES.size() - 1);
        assertTrue(slam.slam);
        OdometryPathFlow.Mark last = slam.cycle.get(slam.cycle.size() - 1);
        assertEquals(0, Math.hypot(last.xIn, last.yIn), 0);
        assertEquals(0, last.hdgDeg, 0);
        assertEquals(OdometryPathFlow.FRONT, last.wall);
        double halfDiag = Math.hypot(252, 337 / 2.0), px = 0, ph = 0;
        int front = 0, side = 0;
        for (OdometryPathFlow.Mark m : slam.cycle) {
            if (m.hdgDeg != ph) { // turning in place: the far corner must stay off the wall (front reach 252 at x = 0)
                assertEquals("turns happen in place", px, m.xIn * MM, 1e-9);
                assertTrue("corner clears wall", m.xIn * MM + halfDiag < 252);
            }
            if (m.wall == OdometryPathFlow.FRONT) front++;
            if (m.wall == OdometryPathFlow.SIDE) side++;
            assertTrue("never past the wall", m.xIn * MM <= OdometryPathFlow.SIDE_CONTACT_MM + 1e-9);
            px = m.xIn * MM; ph = m.hdgDeg;
        }
        assertEquals(3, front);
        assertEquals(2, side);
        for (Route r : OdometryPathFlow.ROUTES) assertEquals(r.name, r.name.equals("SLAM"), r.slam);
    }

    @Test
    public void slamRecordsContactsWithoutHandsAndGradesOnlyTheWallAxis() {
        OdometryPathFlow f = startSlam(true); // every-mark toggle is ignored: SLAM chains
        runSlam(f, new double[]{2, 5, -4}, new double[]{-10, -13});
        assertEquals(5, f.results().size()); // contacts recorded with no button press
        f.onPose(3, 4, Math.toRadians(0.5), true, false);
        f.onButton(Button.A);
        assertEquals("moving: refused", State.ALIGN, f.state());
        f.onPose(3, 4, Math.toRadians(0.5), true, true); // operator pressed it flat at START
        f.onButton(Button.A);
        assertEquals(State.DONE, f.state());
        List<Result> res = f.results();
        assertEquals(6, res.size());
        // front contacts vs the FIRST front contact (x = 2): 0, +3, -6; y slid but isn't graded
        assertEquals(0, res.get(0).ex, 1e-9);
        assertEquals(3, res.get(1).ex, 1e-9);
        assertEquals(0, res.get(2).ex, 1e-9); // first SIDE contact is its own reference
        assertEquals(-10, res.get(2).x - OdometryPathFlow.SIDE_CONTACT_MM, 1e-9); // vs geometry: logged only
        for (int i = 0; i < 5; i++) assertEquals(0, res.get(i).ey, 0); // contacts: along-wall not graded
        assertEquals(0, res.get(2).errMm(), 1e-9);
        assertEquals(3, res.get(3).errMm(), 1e-9); // side -13 vs first side -10
        assertEquals(6, res.get(4).errMm(), 1e-9); // last front contact -4 vs first front 2
        for (int i = 0; i < 5; i++) assertEquals(0, res.get(i).eh, 1e-9); // all 0.3 deg: same as each reference
        Result end = res.get(5); // hand alignment vs START: x, y and heading all graded
        assertEquals(5, end.errMm(), 1e-9);
        assertEquals(0.5, end.eh, 1e-9);
        OdometryPathFlow.Summary sm = OdometryPathFlow.history().get(0);
        assertEquals("WALL", sm.mode);
        assertEquals(5, sm.closureMm, 1e-9);
        assertTrue(sm.csv().startsWith("SLAM,1,WALL,"));
    }

    @Test
    public void slamStallInFreeSpaceStopsTheRunAndADoesNotGrade() {
        OdometryPathFlow f = startSlam(false);
        f.onPose(-10, 0, 0, true, true); // back-off stalled 40 mm short
        f.onDriveDone(false, true);
        assertEquals(State.ALIGN, f.state()); // not chained into the turn
        assertEquals(0, f.cur());
        f.onButton(Button.A);
        assertEquals(State.ALIGN, f.state());
        assertEquals(0, f.results().size());
        int leg = f.legId();
        f.onButton(Button.B);
        assertEquals(State.DRIVING, f.state());
        assertNotEquals(leg, f.legId());
        f.onPose(-50, 0, 0, true, true);
        f.onDriveDone(false, false);
        f.onPose(0, 0, 0, true, true);
        f.onDriveDone(true, false); // wall leg timed out (never got still)
        assertEquals(State.ALIGN, f.state());
        assertEquals(0, f.results().size());
    }

    @Test
    public void slamScreensAndLogRowsFit() {
        OdometryPathFlow f = startSlam(false);
        for (String line : f.screen()) assertTrue(line, line.length() <= 44);
        runSlam(f, new double[]{1, 2, 3}, new double[]{4, 5});
        for (String line : f.screen()) assertTrue(line, line.length() <= 44);
        f.onPose(0, 0, 0, true, true);
        f.onButton(Button.A);
        assertEquals(State.DONE, f.state());
        for (String line : f.screen()) assertTrue(line, line.length() <= 44);
        int cols = OdometryPathFlow.LOG_HEADER.split(",", -1).length;
        int walls = 0;
        for (String row : f.drainLog()) {
            assertEquals(row, cols, row.split(",", -1).length);
            if (row.contains(",WALL FRONT ") || row.contains(",WALL SIDE ")) walls++;
        }
        assertEquals(5, walls);
        assertEquals(15, f.marks().size()); // 14-leg cycle + the END back-out
        f.onButton(Button.B);
        f.onButton(Button.A); // READY
        for (String line : f.screen()) assertTrue(line, line.length() <= 44);
    }

    @Test
    public void freeformSummaryIsClosureOverPath() {
        OdometryPathFlow.Summary sm = OdometryPathFlow.Summary.freeform(10000, 720, 25, -1.5);
        assertEquals(0.25, sm.closurePct(), 1e-9);
        assertEquals(-0.75, sm.degPer360(), 1e-9);
        assertTrue(sm.csv(), sm.csv().startsWith("FREEFORM,1,FREE,10000.0,10000.0,"));
        assertEquals(OdometryPathFlow.Summary.CSV_HEADER.split(",").length, sm.csv().split(",", -1).length);
    }
}
