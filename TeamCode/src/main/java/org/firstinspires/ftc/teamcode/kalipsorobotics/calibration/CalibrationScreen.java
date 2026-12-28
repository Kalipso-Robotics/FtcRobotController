package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationFlow.Button;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationFlow.Measured;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationFlow.State;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationFlow.Task;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.FlipResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.PushResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.SpinResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.PodCounts;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Locale;

/**
 * Spec 006: telemetry text for CalibrateOdometryPods (contracts/operator-controls.md). Pure; the
 * OpMode shows these lines in MONOSPACE. Every screen ends with a gamepad drawing that labels only
 * the buttons active in that state (FR-004).
 */
public final class CalibrationScreen {
    private CalibrationScreen() {}

    /** Buttons that do something in each state (data-model.md transitions). */
    public static EnumSet<Button> activeButtons(State s) {
        switch (s) {
            case MENU: return EnumSet.of(Button.UP, Button.DOWN, Button.A);
            case READY:
            case RUNNING: return EnumSet.of(Button.A, Button.B);
            case ENTER_DISTANCE: return EnumSet.of(Button.UP, Button.DOWN, Button.LEFT, Button.RIGHT, Button.A, Button.B);
            case RESULT: return EnumSet.of(Button.A, Button.B, Button.Y);
            default: return EnumSet.of(Button.B); // SUMMARY
        }
    }

    /** Three-line drawing: dpad on the left, face buttons on the right; inactive buttons are '.'. X is never used. */
    public static List<String> gamepad(EnumSet<Button> on) {
        List<String> out = new ArrayList<>();
        out.add(String.format("    %s          %s", c(on, Button.UP, '^'), c(on, Button.Y, 'Y')));
        out.add(String.format("  %s   %s      .   %s", c(on, Button.LEFT, '<'), c(on, Button.RIGHT, '>'), c(on, Button.B, 'B')));
        out.add(String.format("    %s          %s", c(on, Button.DOWN, 'v'), c(on, Button.A, 'A')));
        return out;
    }

    private static char c(EnumSet<Button> on, Button b, char label) { return on.contains(b) ? label : '.'; }

    private static String legend(CalibrationFlow f) {
        switch (f.state()) {
            case MENU: return "^v select   A open";
            case READY: return "A zero+start   B menu";
            case RUNNING: return f.task() == Task.SIGNS ? "A re-zero   B done"
                    : f.task() == Task.SPIN || f.task() == Task.FLIP ? "A re-zero   B stop+evaluate" : "A re-zero   B stop";
            case ENTER_DISTANCE: return "^v 1in  <> 1/16in  A accept  B discard";
            case RESULT: return "A next trial  Y undo  B menu";
            default: return "B menu";
        }
    }

    // ================================================================== render

    public static List<String> render(CalibrationFlow f) {
        List<String> l = new ArrayList<>();
        l.add(f.state() == State.MENU ? "CALIBRATE ODOMETRY PODS" : "CALIBRATE: " + f.task().label + "  [" + f.state() + "]");
        if (f.signs().anyReversed() && f.state() != State.SUMMARY) {
            l.add("! SIGN REVERSED: " + String.join(", ", f.signs().blame()) + " - results invalid");
        }
        switch (f.state()) {
            case MENU: menu(f, l); break;
            case READY: ready(f, l); break;
            case RUNNING: running(f, l); break;
            case ENTER_DISTANCE: distance(f, l); break;
            case RESULT: result(f, l); break;
            case SUMMARY: summary(f, l, null); break;
        }
        if (!f.message().isEmpty()) l.add(">> " + f.message());
        l.add("");
        l.addAll(gamepad(activeButtons(f.state())));
        l.add(legend(f));
        return l;
    }

    private static void menu(CalibrationFlow f, List<String> l) {
        for (Task t : Task.values()) {
            l.add((t == f.selected() ? "> " : "  ") + String.format("%-8s", t.label) + menuStatus(f, t));
        }
        l.add(f.latestOk() ? "sensors: OK" : "sensors: no valid data (Start pressed? IMU RUNNING?)");
    }

    private static String menuStatus(CalibrationFlow f, Task t) {
        List<Measured> m = f.measured();
        switch (t) {
            case SIGNS: {
                SignCheck s = f.signs();
                if (s.anyReversed()) return s.blame().size() + " REVERSED";
                return s.allSeen() ? "all OK" : "not done";
            }
            case PUSH_X: return "n=" + f.acceptedCount(t) + " X " + m.get(0).verdict + " X2 " + m.get(1).verdict;
            case PUSH_Y: return "n=" + f.acceptedCount(t) + " Y " + m.get(2).verdict;
            case SPIN: return "n=" + f.acceptedCount(t) + " S " + m.get(3).verdict + " T " + m.get(4).verdict;
            case FLIP: return "n=" + f.acceptedCount(t) + " X " + m.get(5).verdict + " Y " + m.get(6).verdict;
            default: return "";
        }
    }

    /** Procedure text from contracts/operator-controls.md. */
    static List<String> procedure(Task t) {
        List<String> p = new ArrayList<>();
        switch (t) {
            case SIGNS:
                p.add("A zero. Push FORWARD ~15 cm.");
                p.add("A. Turn LEFT ~90 deg.");
                p.add("A. Slide LEFT ~15 cm. B.");
                break;
            case PUSH_X:
                p.add("1 Mark floor at mid front/back face");
                p.add("2 A to zero");
                p.add("3 Push straight FORWARD along wall");
                p.add("  exactly 72 in = 3 tile seams");
                p.add("4 B. A accepts 72 (dpad if missed)");
                break;
            case PUSH_Y:
                p.add("1 Mark floor at side face, level");
                p.add("  with the Y pod");
                p.add("2 A to zero");
                p.add("3 Push straight LEFT along wall");
                p.add("  exactly 72 in = 3 tile seams");
                p.add("4 B. A accepts 72 (dpad if missed)");
                break;
            case SPIN:
                p.add("1 Square against wall");
                p.add("2 Hands off until settle done");
                p.add("  (any motion restarts it)");
                p.add("3 A, turn 5+ full turns,");
                p.add("  no lift/tilt (max ~1 turn/s)");
                p.add("4 Finish square on same wall, B");
                p.add("5 Do both directions (CW + CCW)");
                break;
            case FLIP:
                p.add("Do SPIN first (scalar must be right)");
                p.add("1 Seat in taped footprint outline");
                p.add("  (or tight in a field corner)");
                p.add("2 A to zero");
                p.add("3 Turn 180 ON THE FLOOR - NO LIFT");
                p.add("4 Re-seat in same outline, B");
                p.add("5 3+ flips, alternate CW/CCW");
                break;
            default:
        }
        return p;
    }

    private static void ready(CalibrationFlow f, List<String> l) {
        l.addAll(procedure(f.task()));
        if (f.task() == Task.SPIN) {
            double s = f.settleRemainingS();
            l.add(s > 0 ? String.format(Locale.US, "settle: keep still %.1f s", s) : "settle: done, A to start");
            l.add("mm from " + f.trackCpmSource() + " counts/mm");
        }
        if (f.task() == Task.SIGNS) signLatches(f, l);
        if (f.task() == Task.FLIP) l.add(f.latestLoc().valid ? "board position OK" : "NO BOARD POSITION");
        l.add((f.latestOk() ? "sensors OK" : "NO VALID DATA") + "  invalid=" + f.invalidCount());
        l.add("accepted trials: " + f.acceptedCount(f.task()));
    }

    private static void running(CalibrationFlow f, List<String> l) {
        PodCounts b = f.baseline(), p = f.latest();
        int dx = p.x - b.x, dx2 = p.x2 - b.x2, dy = p.y - b.y;
        double c = CalibrationMath.SPEC_CPM;
        l.add(String.format(Locale.US, "X  %7d  %6.0f mm", dx, dx / c));
        l.add(String.format(Locale.US, "X2 %7d  %6.0f mm", dx2, dx2 / c));
        l.add(String.format(Locale.US, "Y  %7d  %6.0f mm", dy, dy / c));
        HeadingTracker h = f.tracker();
        l.add(String.format(Locale.US, "heading %.2f deg", Math.toDegrees(h.total())));
        switch (f.task()) {
            case SPIN:
                l.add(String.format(Locale.US, "turns %.2f  max step %.1f deg",
                        h.total() / (2 * Math.PI), Math.toDegrees(h.maxStep())));
                break;
            case PUSH_X:
            case PUSH_Y: {
                boolean xPush = f.task() == Task.PUSH_X;
                double along = xPush ? (Math.abs(dx) + Math.abs(dx2)) / 2.0 : Math.abs(dy);
                double cross = xPush ? Math.abs(dy) : Math.abs((dx + dx2) / 2.0);
                l.add(String.format(Locale.US, "turned %.2f deg (max %.0f)",
                        Math.toDegrees(h.maxDeviation()), CalibrationMath.MAX_PUSH_HEADING_DEG));
                l.add(String.format(Locale.US, "cross-axis %.1f %% (max %.0f)",
                        along > 0 ? 100 * cross / along : 0, 100 * CalibrationMath.MAX_CROSS_AXIS_FRAC));
                break;
            }
            case FLIP: {
                double rot = Math.toDegrees(f.tracker().total());
                l.add(String.format(Locale.US, "rotated %.1f deg (need 180 +-%.0f)", rot, CalibrationMath.MAX_FLIP_ERR_DEG));
                l.add(String.format(Locale.US, "board moved %d / %d mm", f.latestLoc().xMm - f.baseLoc().xMm,
                        f.latestLoc().yMm - f.baseLoc().yMm));
                break;
            }
            default:
                signLatches(f, l);
        }
        l.add("invalid samples: " + f.trialInvalidCount());
    }

    private static void signLatches(CalibrationFlow f, List<String> l) {
        SignCheck s = f.signs();
        l.add("forward " + s.forward() + "  X " + s.x() + "  X2 " + s.x2());
        l.add("turn L  " + s.turnLeft() + "  IMU " + s.imu());
        l.add("slide L " + s.slideLeft() + "  Y " + s.y());
    }

    private static void distance(CalibrationFlow f, List<String> l) {
        l.add("Taped distance, mark-to-mark:");
        l.add(String.format(Locale.US, "  %s in  (%.1f mm)", inches(f.distanceIn()), f.distanceIn() * CalibrationMath.MM_PER_IN));
        l.add(f.distanceIn() == CalibrationFlow.DEFAULT_DISTANCE_IN
                ? "preset (3 tiles): A accepts" : "adjusted: A accepts");
        l.add(String.format(Locale.US, "minimum %.0f in", CalibrationMath.MIN_PUSH_IN));
    }

    /** 72.1875 -> "72 3/16". */
    static String inches(double in) {
        long sixteenths = Math.round(in * 16);
        long whole = sixteenths / 16, rem = sixteenths % 16, den = 16;
        while (rem != 0 && rem % 2 == 0) { rem /= 2; den /= 2; }
        return rem == 0 ? Long.toString(whole) : whole + " " + rem + "/" + den;
    }

    private static void result(CalibrationFlow f, List<String> l) {
        if (f.task() == Task.FLIP) {
            FlipResult r = f.lastFlip();
            l.add(r.accepted ? "ACCEPTED" : "REJECTED");
            for (String reason : r.reasons) l.add("  - " + reason);
            if (r.start.valid && r.end.valid) {
                l.add(String.format(Locale.US, "rotated %.2f deg  error %.1f / %.1f mm",
                        Math.toDegrees(r.rotationRad), r.ex, r.ey));
                l.add(String.format(Locale.US, "TCP X %.1f  Y %.1f", r.tcpX, r.tcpY));
            }
            l.add("invalid samples: " + f.trialInvalidCount());
            for (Measured m : f.measured()) if (belongs(f.task(), m.name)) l.addAll(stat(m));
            return;
        }
        boolean spin = f.task() == Task.SPIN;
        PushResult p = spin ? null : f.lastPush();
        SpinResult s = spin ? f.lastSpin() : null;
        boolean accepted = spin ? s.accepted : p.accepted;
        List<String> reasons = spin ? s.reasons : p.reasons;
        l.add(accepted ? "ACCEPTED" : "REJECTED");
        for (String r : reasons) l.add("  - " + r);
        if (spin) {
            l.add(String.format(Locale.US, "N=%d %s  reported %.3f turns", s.n, s.ccw ? "CCW" : "CW", s.reportedRad / (2 * Math.PI)));
            l.add(String.format(Locale.US, "scalar %.5f  track %.2f mm", s.scalar, s.trackMm));
        } else if (p.axis == CalibrationMath.Axis.X) {
            l.add(String.format(Locale.US, "cpm X %.3f  X2 %.3f", p.cpmX, p.cpmX2));
        } else {
            l.add(String.format(Locale.US, "cpm Y %.3f", p.cpmY));
        }
        l.add("invalid samples: " + f.trialInvalidCount());
        for (Measured m : f.measured()) {
            if (belongs(f.task(), m.name)) l.addAll(stat(m));
        }
    }

    static boolean belongs(Task t, String name) {
        switch (t) {
            case PUSH_X: return name.equals("COUNTS_PER_MM_X") || name.equals("COUNTS_PER_MM_X2");
            case PUSH_Y: return name.equals("COUNTS_PER_MM_Y");
            case SPIN: return name.equals("IMU_HEADING_SCALAR") || name.equals("TRACK_WIDTH_MM");
            case FLIP: return name.startsWith("TCP");
            default: return false;
        }
    }

    static List<String> stat(Measured m) {
        List<String> out = new ArrayList<>();
        out.add(m.name + ": " + m.verdict);
        if (m.stats.n == 0) {
            out.add(String.format(Locale.US, "  n=0  current %s", fmt(m.name, m.current)));
        } else {
            out.add(String.format(Locale.US, "  n=%d mean %s sd %s", m.stats.n, fmt(m.name, m.value), fmt(m.name, m.stats.std)));
            out.add(String.format(Locale.US, "  +-%s  current %s", hw(m), fmt(m.name, m.current)));
        }
        if (!m.note.isEmpty()) out.add("  " + m.note);
        return out;
    }

    static String hw(Measured m) {
        if (Double.isInfinite(m.stats.halfWidth)) return "inf";
        return m.targetIsPercent ? String.format(Locale.US, "%.2f%%", m.shownHalfWidth())
                : String.format(Locale.US, "%.2fmm", m.shownHalfWidth());
    }

    /** Decimals per constant: counts/mm 3, scalar 5, track 2 (trial values; the paste value uses 3/4/2). */
    static String fmt(String name, double v) {
        if (name.startsWith("COUNTS")) return String.format(Locale.US, "%.3f", v);
        if (name.startsWith("IMU")) return String.format(Locale.US, "%.5f", v);
        return String.format(Locale.US, "%.2f", v);
    }

    /** SUMMARY: one block per constant, then its paste line when ready. date null = today is unknown (screen). */
    static void summary(CalibrationFlow f, List<String> l, String date) {
        if (f.signs().anyReversed()) l.add("! SIGN REVERSED: " + String.join(", ", f.signs().blame()));
        for (Measured m : f.measured()) {
            l.add(String.format(Locale.US, "%s %s  cur %s", m.name, m.verdict, fmt(m.name, m.current)));
            if (m.stats.n > 0) {
                l.add(String.format(Locale.US, "  meas %s n=%d sd %s +-%s",
                        fmt(m.name, m.value), m.stats.n, fmt(m.name, m.stats.std), hw(m)));
            }
        }
        l.add("paste lines: see log (and below)");
        l.addAll(f.summaryLines(date == null ? f.today() : date));
    }
}
