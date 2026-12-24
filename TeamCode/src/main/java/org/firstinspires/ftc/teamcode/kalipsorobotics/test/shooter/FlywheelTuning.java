package org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KMotor;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * The flywheel tuning sequence, without hardware: FlywheelTuner runs it on the robot, FlywheelTuningTest on a simulated
 * wheel. Math and sources: specs/010-flywheel-tuner/research.md.
 *
 * Model: tau * dw/dt = K * u(t - theta) - w, u = power at 12 V. It gives kf = 1/K, kA = tau/K, kp = tau / (2 K theta).
 * Then a few interleaved trials confirm kP and kA, and current and new constants are compared on the same test.
 *
 * All RPS here are motor RPS, the same number ShooterConfig and the shooter loop use.
 */
public class FlywheelTuning {

    /** Everything the tuner needs from a robot (or the simulator). */
    public interface Rig {
        long nowNs();

        int counts();

        /** The velocity the shooter loop controls on. */
        double hubRps();

        double volts();

        /** B, or the OpMode is stopping. */
        boolean cancelled();

        /** One match-style control loop with these constants. */
        void drive(double targetRps, Constants constants);

        /** Fixed power, as power at 12 V. */
        void openLoop(double power);

        void stop();

        /** Motor power (0 to 1) after voltage compensation. */
        double lastPower();

        /** Waits out the rest of the loop period, then refreshes the sensors. */
        void endLoop();

        /** One key=value event line. */
        void log(String event);

        /** One CSV row, see CSV_HEADER. */
        void row(String csv);
    }

    public static final String CSV_HEADER = "t_ms,phase,trial,target_rps,hub_rps,counts,power,volts,kf,kp,kA";
    /** Cut-offs of a one-sided 5% paired t test. */
    static final double T_3_PAIRS = 2.92, T_4_PAIRS = 2.35;
    static final double[] KP_MULTIPLES = {0.7, 1, 1.5}; // 1.5 keeps a gain margin of about 2.1
    static final double KF_SPREAD_WARN_PCT = 1.5, KF_SPREAD_MAX_PCT = 5;
    /**
     * A gap to the physical limit is normal: near the target the loop reacts one delay late. On simulated wheels that took
     * up to about 5 delays, and even the best possible cutoff saved little of it. Only a gap this much larger is worth chasing.
     */
    static final double SPIN_UP_GAP_MS = 100, SPIN_UP_GAP_DELAYS = 5;
    private static final double GENTLE_POWER = 0.2;
    /** Automatic RPS range: stay this far under SAFE_MAX_RPS, and leave power spare to recover from a ball. */
    static final double SAFE_MARGIN = 1.15, USABLE_POWER = 0.8;
    static final double RANGE_KF_SPREAD_PCT = 3; // the lowest RPS is where one kF still fits this well
    private static final int RANGE_STEPS = 6;
    private static final double MIN_SAFE_MAX_RPS = 25; // below this the encoder's 0.7 RPS steps are too coarse to tune with
    private static final double HALF_WINDOW_S = 0.1; // scoring window: 200 ms, centered
    private static final double LEAD_S = 0.3; // steady part before a profile starts
    private static final double RAMP_STEP = 1.25;
    private static final double RAMP_S = 1.5;

    public static class Constants {
        public final double kf, kp, kA;

        public Constants(double kf, double kp, double kA) {
            this.kf = kf;
            this.kp = kp;
            this.kA = kA;
        }

        private String keys() {
            return f("kf=%.5f kp=%.5f kA=%.5f", kf, kp, kA);
        }
    }

    public static class Settings {
        /** 0 = the tuner finds it on the motor and fills it in here. */
        public double minRps, mainRps, maxTuneRps;
        /** Always set by a person: no sensor can tell what speed the wheel is built for. */
        public double safeMaxRps;
        public double toleranceRps = 0.5;
        public double countsPerRev = 28;
        public double motorRevsPerWheelRev = 1;
        public double matchLoopMs = 20;
        public double minBatteryV = 11.5;
        public double tableSlopeRpsPerM = 0;
        public double countdownS = 3;
        /** Shooter.goToRPS cannot command more than this. */
        public double shooterMaxRps = Double.POSITIVE_INFINITY;

        /** null = ready; else what to fix, in plain words. */
        public String problem() {
            List<String> p = new ArrayList<>();
            if (!(minRps >= 0 && mainRps >= 0 && maxTuneRps >= 0)) p.add("MIN_RPS, MAIN_RPS and MAX_TUNE_RPS cannot be negative (0 = automatic)");
            if (!(safeMaxRps >= MIN_SAFE_MAX_RPS)) p.add(f("SAFE_MAX_RPS must be set, to %.0f or more", MIN_SAFE_MAX_RPS));
            if (p.isEmpty()) {
                // With an automatic top, the other two must fit under the highest it could pick.
                double top = topRps();
                String topName = maxTuneRps > 0 ? "MAX_TUNE_RPS" : f("%.1f, the most SAFE_MAX_RPS allows", top);
                if (minRps > 0 && mainRps > 0 && minRps >= mainRps) p.add("MIN_RPS must be below MAIN_RPS");
                if (mainRps >= top) p.add("MAIN_RPS must be below " + topName);
                if (minRps >= top) p.add("MIN_RPS must be below " + topName);
                if (!(top < safeMaxRps)) p.add("SAFE_MAX_RPS must be above MAX_TUNE_RPS");
                if (maxTuneRps > shooterMaxRps) p.add(f("MAX_TUNE_RPS is above ShooterInterpolationConfig.MAX_RPS (%.0f)", shooterMaxRps));
            }
            if (!(toleranceRps > 0)) p.add("TOLERANCE_RPS must be above 0");
            if (!(countsPerRev > 0)) p.add("COUNTS_PER_REV must be above 0");
            if (!(motorRevsPerWheelRev > 0)) p.add("MOTOR_REVS_PER_WHEEL_REV must be above 0");
            if (!(matchLoopMs >= 5 && matchLoopMs <= 100)) p.add("MATCH_LOOP_MS must be 5 to 100");
            if (!(countdownS >= 3)) p.add("COUNTDOWN_S must be at least 3");
            return p.isEmpty() ? null : String.join("; ", p);
        }

        /** Highest RPS the tuner may aim for. */
        double topRps() {
            return maxTuneRps > 0 ? maxTuneRps : Math.min(safeMaxRps / SAFE_MARGIN, shooterMaxRps);
        }
    }

    public static class Model {
        public double K, tauS, thetaS, kfLow, kfMain, kfHigh, kfSpreadPct;
        /** Fit of steady RPS = slope * u - offset, only for the spin-up limit and ramp planning. */
        double slope, offset;

        Constants constants() {
            return new Constants(1 / K, tauS / (2 * K * thetaS), 0);
        }

        double kA() {
            return tauS / K;
        }

        /** RPS per second available going up from this RPS at this battery voltage. */
        double accel(double rps, double volts) {
            return (slope / KMotor.voltageScale(volts) - offset - rps) / tauS;
        }

        /** RPS per second when coasting down through this RPS. */
        double decel(double rps) {
            return (rps + offset) / tauS;
        }
    }

    /** Target RPS over time: straight lines between points, two points at one time = a jump. */
    static class Profile {
        private final List<double[]> points = new ArrayList<>();

        Profile(double startRps) {
            points.add(new double[]{0, startRps});
        }

        double end() {
            return points.get(points.size() - 1)[0];
        }

        private double last() {
            return points.get(points.size() - 1)[1];
        }

        Profile hold(double seconds) {
            points.add(new double[]{end() + seconds, last()});
            return this;
        }

        Profile jump(double rps) {
            points.add(new double[]{end(), rps});
            return this;
        }

        Profile ramp(double rps, double rate) {
            points.add(new double[]{end() + Math.abs(rps - last()) / rate, rps});
            return this;
        }

        double at(double t) {
            for (int i = points.size() - 1; i > 0; i--) {
                double[] a = points.get(i - 1), b = points.get(i);
                if (t >= b[0]) return b[1];
                if (t >= a[0]) return a[1] + (b[1] - a[1]) * (t - a[0]) / (b[0] - a[0]);
            }
            return points.get(0)[1];
        }
    }

    /** One recorded test. Times are seconds from its start. */
    static class Trial {
        final String label;
        final Constants constants;
        final List<Double> t = new ArrayList<>(), counts = new ArrayList<>(), hub = new ArrayList<>();
        final List<Double> target = new ArrayList<>(), power = new ArrayList<>(), volts = new ArrayList<>();
        double rmsRps = Double.NaN, worstRps = Double.NaN;
        boolean oscillating, hitFullPower;
        double restVolts;
        private final double countsPerRev;

        Trial(String label, Constants constants, double countsPerRev) {
            this.label = label;
            this.constants = constants;
            this.countsPerRev = countsPerRev;
        }

        int size() {
            return t.size();
        }

        double end() {
            return size() == 0 ? 0 : t.get(size() - 1);
        }

        private double revsAt(double time) {
            int hi = Collections.binarySearch(t, time);
            if (hi >= 0) return counts.get(hi) / countsPerRev;
            hi = Math.min(Math.max(-hi - 1, 1), size() - 1);
            double t0 = t.get(hi - 1), t1 = t.get(hi);
            return (counts.get(hi - 1) + (counts.get(hi) - counts.get(hi - 1)) * (time - t0) / (t1 - t0)) / countsPerRev;
        }

        /** True RPS at a time, from encoder counts 100 ms either side: finer than the hub's steps and not delayed. */
        double rpsAt(double time) {
            double from = Math.max(0, time - HALF_WINDOW_S), to = Math.min(end(), time + HALF_WINDOW_S);
            return (revsAt(to) - revsAt(from)) / (to - from);
        }

        /** Fills rms and worst error over [from, to]. */
        Trial score(double from, double to) {
            double sum = 0, worst = 0;
            int n = 0;
            for (int i = 0; i < size(); i++) {
                double time = t.get(i);
                if (time < from || time > to || time < HALF_WINDOW_S || time > end() - HALF_WINDOW_S) continue;
                double error = rpsAt(time) - target.get(i);
                sum += error * error;
                worst = Math.max(worst, Math.abs(error));
                n++;
            }
            rmsRps = n == 0 ? Double.NaN : Math.sqrt(sum / n);
            worstRps = n == 0 ? Double.NaN : worst;
            return this;
        }

        double worstBetween(double from, double to) {
            double rms = rmsRps, all = worstRps;
            double worst = score(from, to).worstRps;
            rmsRps = rms;
            worstRps = all;
            return worst;
        }

        /** Power at 12 V that sample i's motor power is worth. */
        double effectivePower(int i) {
            return power.get(i) / KMotor.voltageScale(volts.get(i));
        }

        /** Motor at a limit (full power, or off) for at least two loops in [from, to]. */
        boolean powerLimited(double from, double to, boolean full) {
            int n = 0;
            for (int i = 0; i < size(); i++) {
                if (t.get(i) >= from && t.get(i) <= to && (full ? power.get(i) >= 0.999 : power.get(i) <= 0.001)) n++;
            }
            return n >= 2;
        }

        /** KpTuner's swing rule on [from, to]; a downward step is mirrored so it reads as an upward one. */
        boolean swings(double from, double to, boolean down) {
            List<Double> times = new ArrayList<>(), rps = new ArrayList<>();
            double goal = target.get(size() - 1);
            for (int i = 0; i < size(); i++) {
                if (t.get(i) < from || t.get(i) >= to) continue;
                goal = target.get(i);
                times.add((t.get(i) - from) * 1000);
                rps.add(down ? 2 * goal - hub.get(i) : hub.get(i));
            }
            return KpTuner.analyze(goal, constants.kp, times, rps).oscillating;
        }
    }

    public static class Result {
        /** PASS, KEEP_CURRENT or FAIL. */
        public String outcome = "FAIL";
        public String reason = "ok";
        public Constants current, proposed;
        public Model model;
        /** RPS this motor holds at USABLE_POWER; NaN = the range was typed in, not measured. */
        public double usableRps = Double.NaN;
        public double trackUpRpsPerS = Double.NaN, trackDownRpsPerS = Double.NaN;
        /** power or error. */
        public String trackUpLimitedBy = "", trackDownLimitedBy = "";
        public double spinUpMs = Double.NaN, spinUpLimitMs = Double.NaN, spinUpGapMs = Double.NaN;
        /** Average error on the shared comparison test; NaN = not compared. */
        public double currentRms = Double.NaN, newRms = Double.NaN;

        public boolean cutoffSuggested() {
            return model != null && spinUpGapMs > SPIN_UP_GAP_MS + 1000 * SPIN_UP_GAP_DELAYS * model.thetaS;
        }

        /** Lines to paste into ShooterConfig; empty unless PASS. */
        public List<String> pasteLines() {
            if (!outcome.equals("PASS")) return Collections.emptyList();
            return Arrays.asList(
                    f("public static double kf = %.5f;", proposed.kf),
                    f("public static double kp = %.5f;", proposed.kp),
                    f("public static double kA = %.5f;", proposed.kA));
        }
    }

    /** Ends a run early. */
    private static class Stopped extends RuntimeException {
        Stopped(String reason) {
            super(reason);
        }
    }

    private final Settings settings;
    private final Constants current;
    private final Rig rig;
    private final Result result = new Result();
    private Model model;
    private long startNs;

    // What the screen shows while running
    private static final String[] PHASES = {"COUNTDOWN", "MODEL", "KP", "KA", "SPINUP", "COMPARE"};
    private int step = 0;
    private String doing = "Not started";
    private double shownTarget = 0;
    private String detail = ""; // extra words for a FAIL
    private boolean finished = false;

    // Guard state
    private int maxCounts;
    private int lastCounts;
    private long lastMoveNs;
    private double rpsAtLastMove;
    private long deadlineNs = Long.MAX_VALUE;

    public FlywheelTuning(Settings settings, Constants current, Rig rig) {
        this.settings = settings;
        this.current = current;
        this.rig = rig;
        result.current = current;
    }

    /** Blocking. Runs everything, always ends with the motor off, and logs exactly one event=final. */
    public Result run() {
        startNs = rig.nowNs();
        try {
            String problem = settings.problem();
            if (problem != null) {
                detail = problem;
                throw new Stopped("settings");
            }
            sequence();
        } catch (Stopped e) {
            result.outcome = "FAIL";
            result.reason = e.getMessage();
        } finally {
            rig.stop();
        }
        finished = true;
        String constants = result.outcome.equals("FAIL") ? ""
                : " " + (result.outcome.equals("PASS") ? result.proposed : current).keys();
        rig.log(f("event=final result=%s reason=%s%s battery=%.2f", result.outcome, result.reason, constants, rig.volts()));
        for (String line : result.pasteLines()) {
            rig.log("event=paste line=\"" + line + "\"");
        }
        return result;
    }

    private void sequence() {
        rig.log(f("event=settings minRps=%.2f mainRps=%.2f maxTuneRps=%.2f safeMaxRps=%.2f toleranceRps=%.2f loopMs=%.0f battery=%.2f",
                settings.minRps, settings.mainRps, settings.maxTuneRps, settings.safeMaxRps, settings.toleranceRps,
                settings.matchLoopMs, rig.volts()));
        resetGuard();
        double startS = seconds();
        while (seconds() - startS < settings.countdownS) {
            doing = f("KEEP CLEAR: the wheel spins up in %.0f s", Math.ceil(settings.countdownS - (seconds() - startS)));
            guard();
            rig.stop();
            rig.endLoop();
        }

        begin(1, "Checking the RPS sensor and measuring the motor (gives kF)");
        model = measureModel();
        result.model = model;

        begin(2, "Finding kP");
        Constants best = chooseKp();

        begin(3, "Following a moving target (testing kA)");
        best = chooseKa(best);
        track(best);

        begin(4, "Timing starts from a full stop");
        spinUp(best);

        begin(5, "Comparing the new constants with the current ones");
        result.proposed = best;
        compare(best);
    }

    // ---- Safety ----

    private double seconds() {
        return (rig.nowNs() - startNs) / 1e9;
    }

    private void resetGuard() {
        maxCounts = lastCounts = rig.counts();
        lastMoveNs = rig.nowNs();
        rpsAtLastMove = 0;
    }

    private void fail(String reason) {
        rig.stop(); // before anything else
        throw new Stopped(reason);
    }

    private void fail(String reason, String why) {
        rig.stop();
        detail = why;
        throw new Stopped(reason);
    }

    /** Called at the start of every loop of every step, before any power command. */
    private void guard() {
        if (rig.cancelled()) fail("cancelled");
        long now = rig.nowNs();
        int counts = rig.counts();
        double hub = rig.hubRps();
        if (Math.abs(hub) > settings.safeMaxRps) fail("overspeed", f("Reached %.1f RPS", Math.abs(hub)));
        maxCounts = Math.max(maxCounts, counts);
        if (maxCounts - counts >= 5) fail("encoderReversed"); // a flywheel never turns backwards
        // Stuck = powered but no new count. A wheel that was turning shows it sooner than one still starting.
        if (counts != lastCounts || rig.lastPower() < 0.1) {
            lastCounts = counts;
            lastMoveNs = now;
            rpsAtLastMove = hub;
        } else if (now - lastMoveNs > (rpsAtLastMove > 5 ? 150e6 : 700e6)) {
            fail("encoderStuck");
        }
        if (now > deadlineNs) fail("timeout");
    }

    private void limitTime(double seconds) {
        deadlineNs = rig.nowNs() + (long) (seconds * 1e9);
    }

    /** Next step: motor off for a moment, and the battery checked while nothing loads it. */
    private void begin(int newStep, String what) {
        step = newStep;
        doing = what;
        restCheck();
    }

    private double restCheck() {
        limitTime(5);
        shownTarget = 0;
        double from = seconds();
        while (seconds() - from < 0.4) {
            guard();
            rig.stop();
            rig.endLoop();
        }
        guard();
        double volts = rig.volts();
        if (volts < settings.minBatteryV) {
            fail("lowBattery", f("Battery is at %.1f V, minimum is %.1f V", volts, settings.minBatteryV));
        }
        return volts;
    }

    // ---- Running and recording ----

    private interface Command {
        void run(double t);
    }

    /** Runs command every loop for a time, recording each loop. */
    private Trial record(Trial trial, double seconds, java.util.function.DoubleUnaryOperator target, Command command) {
        limitTime(seconds + 2);
        double from = seconds();
        double t;
        while ((t = seconds() - from) < seconds) {
            guard();
            shownTarget = target.applyAsDouble(t);
            double hub = rig.hubRps(), volts = rig.volts();
            int counts = rig.counts();
            command.run(t);
            trial.t.add(t);
            trial.counts.add((double) counts);
            trial.hub.add(hub);
            trial.volts.add(volts);
            trial.target.add(shownTarget);
            trial.power.add(rig.lastPower());
            row(trial.label, hub, counts, volts, trial.constants);
            rig.endLoop();
        }
        guard(); // a loop that hung ends the while without a guard
        return trial;
    }

    private void row(String trial, double hub, int counts, double volts, Constants c) {
        rig.row(f("%.1f,%s,%s,%.2f,%.3f,%d,%.4f,%.2f,%.5f,%.5f,%.5f", seconds() * 1000, PHASES[step], trial, shownTarget, hub,
                counts, rig.lastPower(), volts, c.kf, c.kp, c.kA));
    }

    /** Closed loop to a target until it stays in tolerance for 0.3 s; gives up (without failing) after maxS. */
    private void settle(double targetRps, Constants constants) {
        double maxS = 3 + 6 * model.tauS;
        limitTime(maxS + 2);
        shownTarget = targetRps;
        double from = seconds(), insideSince = Double.NaN;
        double[] recent = new double[(int) Math.ceil(100 / settings.matchLoopMs)]; // 100 ms average of the coarse hub RPS
        for (int i = 0; seconds() - from < maxS; i++) {
            guard();
            double hub = rig.hubRps(), volts = rig.volts();
            int counts = rig.counts();
            recent[i % recent.length] = hub;
            rig.drive(targetRps, constants);
            row("settle", hub, counts, volts, constants);
            rig.endLoop();
            double average = 0;
            for (double r : recent) average += r / recent.length;
            if (i < recent.length || Math.abs(average - targetRps) > settings.toleranceRps) {
                insideSince = Double.NaN;
            } else if (Double.isNaN(insideSince)) {
                insideSince = seconds();
            } else if (seconds() - insideSince >= 0.3) {
                break;
            }
        }
        guard();
    }

    /** Settles at the profile's first target, then runs and scores it. */
    private Trial trial(String label, Constants constants, Profile profile) {
        settle(profile.at(0), constants);
        Trial trial = new Trial(label, constants, settings.countsPerRev);
        trial.restVolts = rig.volts();
        record(trial, profile.end(), profile::at, t -> rig.drive(profile.at(t), constants));
        trial.score(0, profile.end());
        trial.hitFullPower = trial.powerLimited(0, profile.end(), true);
        return trial;
    }

    private void logTrial(String phase, Trial t) {
        rig.log(f("event=trial phase=%s label=%s %s rmsRps=%.3f worstRps=%.3f oscillating=%b fullPower=%b volts=%.2f",
                phase, t.label, t.constants.keys(), t.rmsRps, t.worstRps, t.oscillating, t.hitFullPower, t.restVolts));
    }

    // ---- Step 1: sensor and model ----

    private static final Constants NONE = new Constants(0, 0, 0);

    private Trial hold(String label, double power, double seconds) {
        return record(new Trial(label, NONE, settings.countsPerRev), seconds, t -> 0, t -> rig.openLoop(power));
    }

    private Model measureModel() {
        // One gentle hold, in half-second pieces, until the speed gain slows down: enough for a first K and tau.
        Trial all = new Trial("gentle", NONE, settings.countsPerRev);
        double from = seconds();
        double gain = 1;
        while (seconds() - from < 1.5 || (gain > 0.1 && seconds() - from < 12)) {
            double before = all.size() == 0 ? 0 : all.rpsAt(all.end());
            Trial piece = hold("gentle", GENTLE_POWER, 0.5);
            append(all, piece);
            double now = all.rpsAt(all.end());
            gain = now > 0 ? (now - before) / now : 1;
        }
        double[] guess = fit(all, true);
        double k = guess[0], tau = guess[1];

        double kfNext = 1 / k;
        if (settings.minRps == 0 || settings.mainRps == 0 || settings.maxTuneRps == 0) {
            kfNext = findRange(kfNext, tau);
            doing = f("Measuring the motor from %.0f to %.0f RPS (gives kF)", settings.minRps, settings.maxTuneRps);
        }

        // Holds at low, main, high and main. Each one refines the power guess for the next.
        double holdS = MathFunctions.clamp(3 * tau, 2, 10);
        double[] targets = {settings.minRps, settings.mainRps, settings.maxTuneRps, settings.mainRps};
        double[] powers = new double[4];
        Trial moves = new Trial("holds", NONE, settings.countsPerRev);
        Trial[] holds = new Trial[4];
        for (int i = 0; i < 4; i++) {
            powers[i] = kfNext * targets[i];
            if (powers[i] * KMotor.voltageScale(rig.volts()) > 1) {
                fail("outOfTolerance", f("The motor cannot reach %.0f RPS: it would need %.0f%% power", targets[i],
                        100 * powers[i] * KMotor.voltageScale(rig.volts())));
            }
            holds[i] = hold("hold" + (int) Math.round(targets[i]), powers[i], holdS);
            append(moves, holds[i]);
            kfNext = steadyKf(holds[i], tau);
        }
        rig.stop(); // the fit takes a moment: nothing may be powered meanwhile

        double[] fit = fit(moves, false);
        Model m = new Model();
        m.tauS = fit[1];
        m.thetaS = fit[2] + settings.matchLoopMs / 2000; // half a loop: how long a command is held on average
        m.slope = fit[0];
        m.offset = fit[3];
        m.kfLow = steadyKf(holds[0], m.tauS);
        m.kfMain = (steadyKf(holds[1], m.tauS) + steadyKf(holds[3], m.tauS)) / 2;
        m.kfHigh = steadyKf(holds[2], m.tauS);
        m.K = 1 / m.kfMain;
        m.kfSpreadPct = 100 * Math.max(Math.abs(m.kfLow - m.kfMain), Math.abs(m.kfHigh - m.kfMain)) / m.kfMain;
        rig.log(f("event=model K=%.2f tauS=%.3f thetaS=%.3f kfLow=%.5f kfMain=%.5f kfHigh=%.5f kfSpreadPct=%.2f",
                m.K, m.tauS, m.thetaS, m.kfLow, m.kfMain, m.kfHigh, m.kfSpreadPct));

        checkSensor(holds);
        if (!(m.K > 0) || !(m.slope > 0) || fit[1] <= TAU_MIN * 1.01 || fit[1] >= TAU_MAX * 0.99) {
            fail("poorFit", "The wheel did not respond like a flywheel");
        }
        if (m.kfSpreadPct > KF_SPREAD_MAX_PCT) {
            fail("poorFit", f("kF differs by %.1f%% across the RPS range, so one kF cannot fit it", m.kfSpreadPct));
        }
        if (m.kfSpreadPct > KF_SPREAD_WARN_PCT) {
            rig.log(f("event=warning text=\"kF differs by %.1f%% across the RPS range\"", m.kfSpreadPct));
        }
        return m;
    }

    /**
     * Fills in the RPS settings left at 0. Climbs in small steps, so a wrong guess shows up at a safe speed. Highest = where
     * the SAFE_MAX_RPS margin or USABLE_POWER ends the climb. Lowest = the slowest step where one kF still fits up to the
     * highest. Main = halfway. Returns a kf guess for the lowest.
     */
    private double findRange(double kf, double tau) {
        double cap = settings.topRps(), holdS = MathFunctions.clamp(1.5 * tau, 2, 5);
        List<double[]> steps = new ArrayList<>(); // {RPS, kf}
        for (int i = 0; i < RANGE_STEPS; i++) {
            double target = cap * (0.3 + 0.7 * i / (RANGE_STEPS - 1));
            double reachable = USABLE_POWER / KMotor.voltageScale(rig.volts()) / kf;
            boolean outOfPower = reachable <= target;
            if (outOfPower) target = reachable;
            if (outOfPower && i > 0 && target <= steps.get(i - 1)[0]) break;
            doing = f("Finding the RPS range: trying %.0f RPS (never above %.0f)", target, cap);
            Trial h = hold("range" + (int) Math.round(target), kf * target, holdS);
            double measured = steadyKf(h, tau);
            steps.add(new double[]{kf * target / measured, measured});
            kf = measured;
            if (outOfPower) break;
        }
        rig.stop();
        double[] first = steps.get(0), last = steps.get(steps.size() - 1);
        if (steps.size() < 3) {
            fail("tooWeak", f("80%% power only reached %.0f RPS, SAFE_MAX_RPS allows %.0f", last[0], cap));
        }
        // Straight line through the slowest and fastest step: power = a + b * RPS.
        double b = (last[0] * last[1] - first[0] * first[1]) / (last[0] - first[0]), a = first[0] * first[1] - b * first[0];
        result.usableRps = (USABLE_POWER / KMotor.voltageScale(rig.volts()) - a) / b;

        if (settings.maxTuneRps == 0) settings.maxTuneRps = Math.min(last[0], cap);
        double top = settings.maxTuneRps, guess = first[1];
        boolean findMin = settings.minRps == 0, findMain = settings.mainRps == 0;
        for (double[] s : steps) {
            double main = findMain ? ((findMin ? s[0] : settings.minRps) + top) / 2 : settings.mainRps;
            if (findMin && s[0] > Math.min(0.7 * top, 0.9 * main)) break; // too narrow: keep the step below
            guess = s[1];
            if (findMin) settings.minRps = s[0];
            if (findMain) settings.mainRps = main;
            double kfMain = kfAt(steps, main);
            double spread = Math.max(Math.abs(s[1] / kfMain - 1), Math.abs(kfAt(steps, top) / kfMain - 1));
            if (!findMin || 100 * spread <= RANGE_KF_SPREAD_PCT) break;
        }
        rig.log(f("event=range minRps=%.2f mainRps=%.2f maxTuneRps=%.2f usableRps=%.2f steps=%d", settings.minRps,
                settings.mainRps, settings.maxTuneRps, result.usableRps, steps.size()));
        String problem = settings.problem();
        if (settings.minRps == 0) problem = "MAIN_RPS is too low: raise it, or set it to 0 for automatic";
        if (problem != null) fail("settings", problem);
        return guess;
    }

    /** kf at an RPS between the measured steps. */
    private static double kfAt(List<double[]> steps, double rps) {
        for (int i = 1; i < steps.size(); i++) {
            double[] a = steps.get(i - 1), b = steps.get(i);
            if (rps <= b[0] || i == steps.size() - 1) {
                return a[1] + (b[1] - a[1]) * MathFunctions.clamp((rps - a[0]) / (b[0] - a[0]), 0, 1);
            }
        }
        return steps.get(0)[1];
    }

    private static void append(Trial to, Trial piece) {
        double offset = to.size() == 0 ? 0 : to.end() + (to.size() > 1 ? to.end() - to.t.get(to.size() - 2) : 0.02);
        for (double t : piece.t) to.t.add(t + offset);
        to.counts.addAll(piece.counts);
        to.hub.addAll(piece.hub);
        to.target.addAll(piece.target);
        to.power.addAll(piece.power);
        to.volts.addAll(piece.volts);
    }

    /** The hub RPS must agree with the counts, within two of its steps, once the wheel is steady. */
    private void checkSensor(Trial[] holds) {
        double stepRps = 1 / (settings.countsPerRev * 0.05); // the hub counts over 50 ms
        for (Trial h : holds) {
            int bad = 0, n = 0;
            for (int i = 0; i < h.size(); i++) {
                double t = h.t.get(i);
                if (t < h.end() - 1 || t > h.end() - HALF_WINDOW_S) continue;
                n++;
                if (Math.abs(h.hub.get(i) - h.rpsAt(t)) > 2 * stepRps) bad++;
            }
            if (bad > 0.02 * n) {
                fail("sensorNoise", f("RPS readings jump by more than %.1f RPS at a steady speed", 2 * stepRps));
            }
        }
    }

    /**
     * Power at 12 V per steady RPS, from the end of a hold. The wheel may still be creeping, so a parabola through the
     * counts gives its speed and acceleration, and the model says where it would end up: w + tau * dw/dt.
     */
    static double steadyKf(Trial h, double tau) {
        double window = MathFunctions.clamp(tau, 1, 2);
        double from = h.end() - window, mid = h.end() - window / 2;
        double[][] a = new double[3][4];
        double power = 0;
        int n = 0;
        for (int i = 0; i < h.size(); i++) {
            double x = h.t.get(i) - mid;
            if (h.t.get(i) < from) continue;
            addRow(a, new double[]{1, x, x * x}, h.counts.get(i) / h.countsPerRev);
            power += h.effectivePower(i);
            n++;
        }
        double[] p = solve(a);
        return power / n / (p[1] + tau * 2 * p[2]);
    }

    private static final double TAU_MIN = 0.05, TAU_MAX = 12, THETA_MAX = 0.3;

    /**
     * Least-squares fit of the model to the hub RPS: {slope, tau, theta, offset}. For each tau and theta the rest is linear,
     * so a grid that shrinks around the best point finds it. fromRest: one hold from standstill, slope only.
     */
    static double[] fit(Trial h, boolean fromRest) {
        int n = h.size();
        double[] cumulative = new double[n + 1]; // integral of u, for delays that are not whole loops
        double[] time = new double[n + 1];
        for (int i = 0; i < n; i++) {
            time[i] = h.t.get(i);
            double dt = i + 1 < n ? h.t.get(i + 1) - h.t.get(i) : 0;
            cumulative[i + 1] = cumulative[i] + h.effectivePower(i) * dt;
        }
        time[n] = time[n - 1];
        double logTau = Math.log(0.7), logSpan = Math.log(14), theta = THETA_MAX / 2, thetaSpan = THETA_MAX / 2;
        double[] best = null;
        double bestError = Double.POSITIVE_INFINITY;
        for (int round = 0; round < 13; round++) {
            double centerTau = logTau, centerTheta = theta;
            for (int i = -6; i <= 6; i++) {
                double tau = MathFunctions.clamp(Math.exp(centerTau + logSpan * i / 6), TAU_MIN, TAU_MAX);
                for (int j = -5; j <= 5; j++) {
                    double th = MathFunctions.clamp(centerTheta + thetaSpan * j / 5, 0, THETA_MAX);
                    double[] r = fitLinear(h, time, cumulative, tau, th, fromRest);
                    if (r[0] < bestError) {
                        bestError = r[0];
                        best = new double[]{r[1], tau, th, r[2]};
                        logTau = Math.log(tau);
                        theta = th;
                    }
                }
            }
            logSpan *= 0.6; // shrinking faster gets stuck: tau and theta trade off along a narrow valley
            thetaSpan *= 0.6;
        }
        return best;
    }

    /** {squared error, slope, offset} for one tau and theta. */
    private static double[] fitLinear(Trial h, double[] time, double[] cumulative, double tau, double theta, boolean fromRest) {
        int n = h.size(), cursor = 0;
        double[][] a = new double[3][4];
        double yy = 0, response = 0, before = 0;
        double u0 = fromRest ? 0 : h.effectivePower(0);
        for (int i = 0; i < n; i++) {
            if (i > 0) {
                double dt = time[i] - time[i - 1];
                double at = time[i] - theta, sum;
                if (at <= 0) {
                    sum = u0 * at; // before the recording the power is taken as u0
                } else {
                    while (cursor + 1 < n && time[cursor + 1] <= at) cursor++;
                    double span = time[cursor + 1] - time[cursor];
                    sum = cumulative[cursor] + (span > 0 ? (cumulative[cursor + 1] - cumulative[cursor]) * (at - time[cursor]) / span : 0);
                }
                double decay = Math.exp(-dt / tau);
                response = response * decay + (1 - decay) * (sum - before) / dt;
                before = sum;
            } else {
                before = -u0 * theta;
            }
            double y = h.hub.get(i);
            // Basis: response to power, a constant (friction), and the fading start speed.
            addRow(a, new double[]{response, fromRest ? 0 : 1, fromRest ? 0 : Math.exp(-time[i] / tau)}, y);
            yy += y * y;
        }
        double slope, offset = 0, error;
        if (fromRest) {
            slope = a[0][3] / a[0][0];
            error = yy - slope * a[0][3];
        } else {
            double[][] copy = {a[0].clone(), a[1].clone(), a[2].clone()};
            double[] c = solve(copy);
            slope = c[0];
            offset = -c[1];
            error = yy - c[0] * a[0][3] - c[1] * a[1][3] - c[2] * a[2][3];
        }
        return new double[]{Double.isNaN(error) ? Double.POSITIVE_INFINITY : error, slope, offset};
    }

    /** Adds one equation x . c = y to 3x3 normal equations. */
    private static void addRow(double[][] a, double[] x, double y) {
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) a[r][c] += x[r] * x[c];
            a[r][3] += x[r] * y;
        }
    }

    /** Gaussian elimination with pivoting; NaN when singular. */
    private static double[] solve(double[][] a) {
        for (int c = 0; c < 3; c++) {
            int p = c;
            for (int r = c + 1; r < 3; r++) if (Math.abs(a[r][c]) > Math.abs(a[p][c])) p = r;
            double[] swap = a[c];
            a[c] = a[p];
            a[p] = swap;
            for (int r = 0; r < 3; r++) {
                if (r == c) continue;
                double m = a[r][c] / a[c][c];
                for (int k = c; k < 4; k++) a[r][k] -= m * a[c][k];
            }
        }
        return new double[]{a[0][3] / a[0][0], a[1][3] / a[1][1], a[2][3] / a[2][2]};
    }

    // ---- Step 2: kP ----

    private double stepRps() {
        return Math.min(0.1 * settings.mainRps, Math.min(settings.maxTuneRps - settings.mainRps, settings.mainRps - settings.minRps));
    }

    /** Time for a 2 * stepRps move, with room to settle after it. */
    private double segmentS() {
        double top = settings.mainRps + stepRps();
        double rate = Math.min(model.accel(top, rig.volts()), model.decel(settings.mainRps - stepRps()));
        return rate <= 0 ? 3 : MathFunctions.clamp(0.6 + 2 * stepRps() / rate, 1, 3);
    }

    private Profile stepProfile(double segmentS) {
        double main = settings.mainRps, d = stepRps();
        return new Profile(main).hold(LEAD_S).jump(main + d).hold(segmentS).jump(main - d).hold(segmentS).jump(main).hold(segmentS);
    }

    /** Oscillation on each step of stepProfile. */
    private boolean oscillates(Trial t, double segmentS) {
        return t.swings(LEAD_S, LEAD_S + segmentS, false) || t.swings(LEAD_S + segmentS, LEAD_S + 2 * segmentS, true)
                || t.swings(LEAD_S + 2 * segmentS, LEAD_S + 3 * segmentS, false);
    }

    private Constants chooseKp() {
        Constants formula = model.constants();
        double segment = segmentS();
        Profile profile = stepProfile(segment);
        double[][] rms = new double[KP_MULTIPLES.length][3];
        boolean[] oscillating = new boolean[KP_MULTIPLES.length];
        for (int repeat = 0; repeat < 3; repeat++) {
            for (int j = 0; j < KP_MULTIPLES.length; j++) {
                int i = (j + repeat) % KP_MULTIPLES.length; // interleaved, so battery drain favors none of them
                doing = f("Finding kP: test %d of 9", repeat * 3 + j + 1);
                Trial t = trial(f("kp%.1fx#%d", KP_MULTIPLES[i], repeat + 1),
                        new Constants(formula.kf, formula.kp * KP_MULTIPLES[i], 0), profile);
                t.oscillating = oscillates(t, segment);
                logTrial("KP", t);
                rms[i][repeat] = t.rmsRps;
                oscillating[i] |= t.oscillating;
            }
        }
        int pick = pickKp(rms, oscillating);
        if (pick < 0) fail("oscillating", "RPS kept swinging at every kP that was tried");
        return new Constants(formula.kf, formula.kp * KP_MULTIPLES[pick], 0);
    }

    /** The calculated kP (index 1) unless another calm one is clearly better; -1 = none is calm. */
    static int pickKp(double[][] rms, boolean[] oscillating) {
        int base = !oscillating[1] ? 1 : !oscillating[0] ? 0 : -1; // a calm 1.5x above an oscillating 1x is luck
        if (base != 1) return base;
        int pick = 1;
        for (int i : new int[]{0, 2}) {
            if (!oscillating[i] && clearlyLower(rms[i], rms[1], T_3_PAIRS)
                    && (pick == 1 || average(rms[i]) < average(rms[pick]))) {
                pick = i;
            }
        }
        return pick;
    }

    /** Paired one-sided t test on log error: is a lower than b by clearly more than run-to-run variation? */
    static boolean clearlyLower(double[] a, double[] b, double tCritical) {
        int n = a.length;
        double[] d = new double[n];
        for (int i = 0; i < n; i++) d[i] = Math.log(b[i] / a[i]);
        double mean = average(d), variance = 0;
        for (double x : d) variance += (x - mean) * (x - mean) / (n - 1);
        return mean > tCritical * Math.sqrt(variance / n);
    }

    private static double average(double[] a) {
        double sum = 0;
        for (double x : a) sum += x;
        return sum / a.length;
    }

    // ---- Step 3: moving target ----

    /** Up and down at one rate, centered on main RPS and inside the tuning range. */
    private Profile rampProfile(double rate) {
        double span = Math.min(rate * RAMP_S, settings.maxTuneRps - settings.minRps);
        double low = MathFunctions.clamp(settings.mainRps - span / 2, settings.minRps, settings.maxTuneRps - span);
        return new Profile(low).hold(LEAD_S).ramp(low + span, rate).hold(0.6).ramp(low, rate).hold(0.6);
    }

    /** {up start, up end, down start, down end}, each with 0.3 s after it to catch overshoot. */
    private static double[] rampTimes(Profile p) {
        double ramp = (p.end() - LEAD_S - 1.2) / 2;
        return new double[]{LEAD_S, LEAD_S + ramp + 0.3, LEAD_S + ramp + 0.6, LEAD_S + 2 * ramp + 0.9};
    }

    /** A ramp rate the motor can follow with power to spare, both ways. */
    private double easyRate() {
        double rate = 0.5 * Math.min(model.accel(settings.maxTuneRps, rig.volts()), model.decel(settings.minRps));
        return MathFunctions.clamp(rate, 1, 20);
    }

    private Constants chooseKa(Constants c) {
        Constants with = new Constants(c.kf, c.kp, model.kA());
        Profile profile = rampProfile(easyRate());
        double[] off = new double[3], helped = new double[3];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 2; j++) {
                boolean on = (i + j) % 2 == 1;
                doing = f("Testing kA (helps while driving): test %d of 6", i * 2 + j + 1);
                Trial t = trial((on ? "kAon#" : "kAoff#") + (i + 1), on ? with : c, profile);
                logTrial("KA", t);
                (on ? helped : off)[i] = t.rmsRps; // the worst error is one noisy reading
            }
        }
        return clearlyLower(helped, off, T_3_PAIRS) ? with : c;
    }

    /** Raises the ramp rate until the error leaves tolerance, separately for speeding up and slowing down. */
    private void track(Constants c) {
        double[] held = {0, 0};
        String[] limitedBy = {"", ""};
        for (double rate = 1.5; rate <= ShooterConfig.KA_MAX_RATE; rate *= RAMP_STEP) {
            doing = f("Following a target that changes by %.1f RPS per second", rate);
            Profile p = rampProfile(rate);
            double[] times = rampTimes(p);
            // A failed rate gets a second chance, so one bad reading does not end the search.
            for (int attempt = 0; attempt < 2; attempt++) {
                Trial t = trial(f("ramp%.1f#%d", rate, attempt + 1), c, p);
                logTrial("TRACK", t);
                for (int way = 0; way < 2; way++) {
                    if (!limitedBy[way].isEmpty() || held[way] == rate) continue;
                    double from = times[2 * way], to = times[2 * way + 1];
                    if (t.worstBetween(from, to) <= settings.toleranceRps) {
                        held[way] = rate;
                    } else if (attempt == 1) {
                        limitedBy[way] = t.powerLimited(from, to, way == 0) ? "power" : "error";
                    }
                }
                if ((held[0] == rate || !limitedBy[0].isEmpty()) && (held[1] == rate || !limitedBy[1].isEmpty())) break;
            }
            if (!limitedBy[0].isEmpty() && !limitedBy[1].isEmpty()) break;
        }
        result.trackUpRpsPerS = held[0];
        result.trackDownRpsPerS = held[1];
        result.trackUpLimitedBy = limitedBy[0].isEmpty() ? "none" : limitedBy[0];
        result.trackDownLimitedBy = limitedBy[1].isEmpty() ? "none" : limitedBy[1];
        String speed = settings.tableSlopeRpsPerM > 0
                ? f(" upMps=%.2f downMps=%.2f", held[0] / settings.tableSlopeRpsPerM, held[1] / settings.tableSlopeRpsPerM) : "";
        rig.log(f("event=tracking upRpsPerS=%.2f upLimitedBy=%s downRpsPerS=%.2f downLimitedBy=%s%s",
                held[0], result.trackUpLimitedBy, held[1], result.trackDownLimitedBy, speed));
    }

    // ---- Step 4: spin-up ----

    private void spinUp(Constants c) {
        double[] ms = new double[3], limitMs = new double[3];
        for (int i = 0; i < 3; i++) {
            doing = f("Start %d of 3: waiting for the wheel to stop", i + 1);
            waitForStandstill();
            restCheck();
            doing = f("Start %d of 3: full speed from a stop", i + 1);
            Trial t = new Trial("start#" + (i + 1), c, settings.countsPerRev);
            t.restVolts = rig.volts();
            double main = settings.mainRps;
            record(t, MathFunctions.clamp(3 * limitS(t, main), 2, 20), x -> main, x -> rig.drive(main, c));
            t.score(0, t.end());
            t.hitFullPower = t.powerLimited(0, t.end(), true);
            logTrial("SPINUP", t);
            ms[i] = 1000 * enterAndStayS(t, main);
            limitMs[i] = 1000 * limitS(t, main);
            if (Double.isNaN(ms[i])) {
                fail("outOfTolerance", f("The wheel did not settle at %.0f RPS from a full stop", main));
            }
        }
        Arrays.sort(ms);
        Arrays.sort(limitMs);
        result.spinUpMs = ms[1];
        result.spinUpLimitMs = limitMs[1];
        result.spinUpGapMs = ms[1] - limitMs[1];
        rig.log(f("event=spinup ms=%.0f limitMs=%.0f gapMs=%.0f cutoffSuggested=%b",
                result.spinUpMs, result.spinUpLimitMs, result.spinUpGapMs, result.cutoffSuggested()));
    }

    private void waitForStandstill() {
        limitTime(20 + 8 * model.tauS);
        shownTarget = 0;
        int counts = rig.counts();
        double since = seconds();
        while (seconds() - since < 0.3) {
            guard();
            rig.stop();
            rig.endLoop();
            if (Math.abs(rig.counts() - counts) > 1) { // one count of jitter is not turning
                counts = rig.counts();
                since = seconds();
            }
        }
        resetGuard();
    }

    /** When the RPS enters tolerance and stays there for at least 0.3 s, not the first crossing. */
    private double enterAndStayS(Trial t, double targetRps) {
        double inside = Double.NaN;
        for (int i = 0; i < t.size() && t.t.get(i) <= t.end() - HALF_WINDOW_S; i++) {
            if (Math.abs(t.rpsAt(t.t.get(i)) - targetRps) > settings.toleranceRps) {
                inside = Double.NaN;
            } else if (Double.isNaN(inside)) {
                inside = t.t.get(i);
            } else if (t.t.get(i) - inside >= 0.3) {
                return inside;
            }
        }
        return Double.NaN;
    }

    /** The model at full power from a stop, on the voltage this trial saw: no controller can be faster. */
    private double limitS(Trial t, double targetRps) {
        double w = 0, dt = 0.001;
        int i = 0;
        for (double time = 0; time < 30; time += dt) {
            while (i + 1 < t.size() && t.t.get(i + 1) <= time && t.power.get(i + 1) >= 0.999) i++; // voltage under full load
            double volts = t.size() == 0 ? rig.volts() : t.volts.get(i);
            w += dt * model.accel(w, volts);
            if (w >= targetRps - settings.toleranceRps) return time;
        }
        return 30;
    }

    // ---- Step 5: comparison ----

    private void compare(Constants proposed) {
        boolean haveCurrent = current.kf > 0;
        String[] newProblem = limitsProblem("new", proposed);
        if (newProblem != null) fail(newProblem[0], newProblem[1]);
        if (!haveCurrent) {
            rig.log("event=compare currentRms=unset newRms=unset pairs=0 clearlyBetter=true");
            result.outcome = "PASS";
            return;
        }
        String[] currentProblem = limitsProblem("current", current);

        double segment = segmentS(), rate = easyRate();
        Profile profile = stepProfile(segment);
        profile.ramp(settings.maxTuneRps, rate).hold(0.4).ramp(settings.mainRps, rate).hold(0.4);
        double[] old = new double[4], fresh = new double[4];
        int[] done = {0, 0};
        for (int i = 0; i < 8; i++) {
            boolean isNew = i % 4 == 1 || i % 4 == 2; // current, new, new, current: battery drain cancels
            doing = f("Comparing current and new constants: test %d of 8", i + 1);
            int n = done[isNew ? 1 : 0]++;
            Trial t = trial((isNew ? "new#" : "current#") + (n + 1), isNew ? proposed : current, profile);
            t.oscillating = oscillates(t, segment);
            logTrial("COMPARE", t);
            if (isNew && t.oscillating) fail("oscillating", "RPS kept swinging with the new constants");
            (isNew ? fresh : old)[n] = t.rmsRps;
        }
        result.currentRms = average(old);
        result.newRms = average(fresh);
        boolean better = clearlyLower(fresh, old, T_4_PAIRS);
        rig.log(f("event=compare currentRms=%.3f newRms=%.3f pairs=4 clearlyBetter=%b", result.currentRms, result.newRms, better));
        result.outcome = better || currentProblem != null ? "PASS" : "KEEP_CURRENT";
    }

    /** Holds low, main and high RPS: null when the average error is in tolerance at each, else {reason, what went wrong}. */
    private String[] limitsProblem(String who, Constants c) {
        String[] problem = null;
        for (double rps : new double[]{settings.minRps, settings.mainRps, settings.maxTuneRps}) {
            doing = f("Checking the %s constants at %.0f RPS", who, rps);
            Trial t = trial(who + "At" + (int) Math.round(rps), c, new Profile(rps).hold(1.2));
            t.oscillating = t.swings(0, t.end() + 1, false);
            logTrial("COMPARE", t);
            double error = (t.counts.get(t.size() - 1) - t.counts.get(0)) / settings.countsPerRev / t.end() - rps;
            if (problem == null && t.oscillating) {
                problem = new String[]{"oscillating", f("RPS kept swinging at %.0f RPS", rps)};
            } else if (problem == null && Math.abs(error) > settings.toleranceRps) {
                problem = new String[]{"outOfTolerance",
                        f("Average error at %.0f RPS was %+.2f RPS, more than %.2f", rps, error, settings.toleranceRps)};
            }
        }
        return problem;
    }

    // ---- What people read ----

    /** The Driver Station screen, in plain words. key=value lines are only for the logs. */
    public List<String> screen() {
        List<String> s = new ArrayList<>();
        if (!finished) {
            s.add(step == 0 ? doing : f("STEP %d of 5: %s", step, doing));
            s.add("Press B to stop");
            s.add("");
            s.add(shownTarget > 0 ? f("Target %.1f RPS,  actual %.1f RPS", shownTarget, rig.hubRps()) : f("Actual %.1f RPS", rig.hubRps()));
            s.add(f("Motor power %.0f%%,  battery %.1f V", 100 * rig.lastPower(), rig.volts()));
            return s;
        }
        if (result.outcome.equals("FAIL")) {
            s.add(result.reason.equals("cancelled") ? "STOPPED: no result, do not change ShooterConfig"
                    : "FAILED: do not change ShooterConfig");
            s.add(explain(result.reason));
            if (!detail.isEmpty()) s.add(detail);
            if (!result.reason.equals("cancelled")) s.add("(reason=" + result.reason + " in the log)");
            return s;
        }
        if (result.outcome.equals("PASS")) {
            s.add("PASS: copy these 3 lines into ShooterConfig");
            s.add("");
            s.addAll(result.pasteLines());
            if (result.proposed.kA == 0) s.add("(kA is 0 because it did not clearly help)");
        } else {
            s.add("KEEP CURRENT: your constants are already as good. Change nothing.");
        }
        s.add("");
        s.add("HOW GOOD IT IS");
        s.add(f("Tuned from %.0f to %.0f RPS, mostly at %.0f", settings.minRps, settings.maxTuneRps, settings.mainRps));
        if (!Double.isNaN(result.usableRps)) {
            s.add(f("This motor can hold about %.0f RPS and still have power to recover%s", result.usableRps,
                    result.usableRps > settings.maxTuneRps * 1.05 ? f(" (SAFE_MAX_RPS %.0f kept this run lower)", settings.safeMaxRps) : ""));
        }
        s.add(Double.isNaN(result.currentRms) ? "No current constants to compare with"
                : f("Average error on the same test: current %.2f RPS, new %.2f RPS", result.currentRms, result.newRms));
        s.add(f("Spin-up: 0 to %.0f RPS in %.2f s (this motor's limit is %.2f s)", settings.mainRps, result.spinUpMs / 1000,
                result.spinUpLimitMs / 1000));
        if (result.cutoffSuggested()) s.add("Spin-up is slower than it should be: a learned cutoff may be worth adding");
        s.add(trackLine("Target rising", result.trackUpRpsPerS, result.trackUpLimitedBy));
        s.add(trackLine("Target falling", result.trackDownRpsPerS, result.trackDownLimitedBy));
        if (model.kfSpreadPct > KF_SPREAD_WARN_PCT) {
            s.add(f("Note: kF differs by %.1f%% between low and high RPS", model.kfSpreadPct));
        }
        if (settings.motorRevsPerWheelRev != 1) {
            s.add(f("Wheel speed at main: %.1f RPS (all other numbers are motor RPS)", settings.mainRps / settings.motorRevsPerWheelRev));
        }
        return s;
    }

    private String trackLine(String way, double rate, String limitedBy) {
        String speed = settings.tableSlopeRpsPerM > 0 ? f(" = driving %.1f m/s", rate / settings.tableSlopeRpsPerM) : "";
        String why = limitedBy.equals("power") ? (way.equals("Target rising") ? "motor is at full power" : "motor is already off, the wheel is coasting")
                : limitedBy.equals("error") ? "limited by sensor delay" : "highest rate tested";
        return f("%s: stays within %.1f RPS up to %.1f RPS per second%s (%s)", way, settings.toleranceRps, rate, speed, why);
    }

    static String explain(String reason) {
        switch (reason) {
            case "cancelled": return "You stopped the run.";
            case "settings": return "Settings need fixing on Dashboard, under FlywheelTuner:";
            case "lowBattery": return "Battery too low. Put in a charged battery and run again.";
            case "overspeed": return "The wheel went over SAFE_MAX_RPS. Check SAFE_MAX_RPS and the encoder.";
            case "encoderStuck": return "Motor had power but the encoder did not move. Check the encoder cable and that the wheel turns freely.";
            case "encoderReversed": return "The encoder counted backwards. Flip ShooterConfig.SHOOTER_MOTOR_DIRECTION or check the wiring.";
            case "tooWeak": return "The motor is too weak or the wheel too stiff. Check for rubbing and the battery.";
            case "timeout": return "A test took too long. Check that the wheel spins and stops freely.";
            case "sensorNoise": return "The RPS sensor is too jumpy to tune with. Check the encoder cable and COUNTS_PER_REV.";
            case "poorFit": return "The wheel did not behave predictably. Check for rubbing, a loose wheel or a slipping belt.";
            case "outOfTolerance": return "The wheel could not hold the RPS it was asked for.";
            case "oscillating": return "The RPS kept swinging up and down.";
            default: return "Something went wrong.";
        }
    }

    /** '.' decimals in every locale: the lines get pasted into Java. */
    private static String f(String format, Object... args) {
        return String.format(Locale.US, format, args);
    }
}
