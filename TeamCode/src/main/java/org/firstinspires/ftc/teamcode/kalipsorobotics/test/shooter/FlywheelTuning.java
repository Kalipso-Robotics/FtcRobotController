package org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KMotor;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * The flywheel tuning sequence, without hardware: FlywheelTuner runs it on the robot, FlywheelTuningTest on a simulated
 * wheel. Math and sources: specs/010-flywheel-tuner/research.md.
 *
 * System identification with the same model and tests as PurePursuit's (FeedforwardPathFollowCalibration):
 *     power at 12 V = kS + kV * RPS + kA * (RPS per second)
 * Slow power ramps give kS and kV, sudden power steps give kA. A flywheel only turns one way, so ramp up and ramp down take
 * the place of forward and backward. The fit is fitMotor, not PurePursuit's FeedforwardFit: on the logs of 2026-12-23 its kA
 * varied 12% between runs and this one's 3%. A person then sets kP by hand; the rest of the run fits kA and compares the new
 * constants with the current ones.
 *
 * Two motors turn the wheel, always with the same power, and the first one's encoder measures it. So power here is the power of
 * each motor, and kS, kV, kP and kA are for the pair: measure them again after adding or removing a motor. Before anything
 * else each motor turns the wheel alone, because a second motor that is backwards would fight the first.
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

        /** A by-hand step begins with these constants. */
        void startByHand(Constants start, double suggestedKp);

        /** The constants the person wants now. Called every loop of a by-hand step. */
        Constants byHand();

        /** The person asked for the automatic kP search. Only during the run's by-hand step. */
        boolean autoKpPressed();

        /** Target RPS for where the robot is now, while tuning by hand after the run. NaN = automatic steps instead. */
        double drivingTargetRps();

        /** The person is happy with these. */
        boolean accepted();

        /** Balls and intake load the wheel from now on, or not. Only for the steps that need it: it heats the intakes and drains the battery. */
        default void load(boolean on) {
        }

        /** null = fine, else what is wrong with the balls and intake loading the wheel. */
        default String loadProblem() {
            return null;
        }

        /** B, or the OpMode is stopping. */
        boolean cancelled();

        /** One match-style control loop with these constants. */
        void drive(double targetRps, Constants constants);

        /** Fixed power, as power at 12 V. */
        void openLoop(double power);

        /** openLoop on one motor, 1 or 2, with the other one off. */
        void openLoopOne(int motor, double power);

        void stop();

        /** Power of each motor (0 to 1) after voltage compensation. */
        double lastPower();

        /** Waits out the rest of the loop period, then refreshes the sensors. */
        void endLoop();

        /** One key=value event line. */
        void log(String event);

        /** One CSV row, see CSV_HEADER. */
        void row(String csv);
    }

    public static final String CSV_HEADER = "t_ms,phase,trial,target_rps,hub_rps,counts,power,volts,ks,kV,kp,kA";
    /** Cut-offs of a one-sided 5% paired t test. */
    static final double T_3_PAIRS = 2.92, T_4_PAIRS = 2.35;
    private static final double T_KA = 2.57; // one-sided 1%, 20 tests less 3 fitted numbers
    /**
     * A gap to the physical limit is normal: near the target the loop reacts one delay late. On simulated wheels that took
     * up to about 5 delays, and even the best possible cutoff saved little of it. Only a gap this much larger is worth chasing.
     */
    static final double SPIN_UP_GAP_MS = 100, SPIN_UP_GAP_DELAYS = 5;
    private static final double DRIVING_CYCLE_S = 3; // driving has no repeating pattern: score this much at a time
    private static final int KP_HISTORY = 4;
    private static final double MIN_SAFE_MAX_RPS = 25; // below this the encoder's 0.7 RPS steps are too coarse to tune with
    private static final double HALF_WINDOW_S = 0.1; // scoring window: 200 ms, centered
    private static final double LEAD_S = 0.3; // steady part before a profile starts
    private static final double CHECK_REVS = 5, CHECK_POWER_PER_S = 0.2; // each motor alone: how far, and how fast its power rises
    private static final double RAMP_STEP = 1.25;
    private static final double RAMP_S = 1.5;
    /**
     * Average power change per loop that means the motor is slamming on and off. The hub RPS moves in 0.7 steps, so kP 0.2
     * moves the power 0.14 per step and stays under this. Real log of 2026-12-23: kP 0.6 gave up to 0.17, 0.8 and up 0.18 to 0.34.
     */
    static final double SLAM_POWER_JUMP = 0.18;
    /** Lowest kP of the automatic search, as a share of highestKp. */
    private static final double AUTO_KP_FROM = 0.6;
    /**
     * The search only takes a kP if this many times more was also calm on the real wheel. The model does not limit it: it only
     * says where to look. The room is for what changes after tuning: battery, friction, a slower loop.
     */
    static final double KP_ROOM = 1.25;
    /** The most error a higher kP may cost, as measured on the wheel. One test repeats within about 2%. */
    private static final double KP_GIVE = 1.03;

    public static class Constants {
        public final double ks, kV, kp, kA;

        public Constants(double ks, double kV, double kp, double kA) {
            this.ks = ks;
            this.kV = kV;
            this.kp = kp;
            this.kA = kA;
        }

        boolean sameAs(Constants o) {
            return ks == o.ks && kV == o.kV && kp == o.kp && kA == o.kA;
        }

        /** Typed by a person, so it may be anything. */
        boolean valid() {
            return ks >= 0 && kV >= 0 && kp >= 0 && kA >= 0 && ks + kV + kp + kA < Double.POSITIVE_INFINITY;
        }

        private String keys() {
            return f("ks=%.6f kV=%.6f kp=%.6f kA=%.6f", ks, kV, kp, kA);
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
        /** How fast the robot drives toward or away from the Hive in the driving test, and how much that test counts for kP. */
        public double driveMps = 1.3, driveWeight = 0.5;
        public double countdownS = 3;
        /** Power added per second in the slow ramps. Slow, so the wheel's acceleration takes little of the power. */
        public double rampPowerPerS = 0.05;
        /**
         * Friction can hold a wheel at rest, so the first ramp may reach this power before no movement counts as a dead
         * encoder. Not higher: with the encoder unplugged the wheel turns unseen up to here.
         */
        public double startPower = 0.35;
        /** Power of the sudden steps, as a share of the ramp's highest power. At 0.8 they end at or under the ramp's top speed. */
        public double stepShare = 0.8;
        /** Automatic RPS range: aim this many times under safeMaxRps, and keep power spare to recover from a ball. */
        public double safeMargin = 1.15, usablePower = 0.8;
        /** Automatic lowest RPS, as a share of the highest. */
        public double lowestShare = 0.3;
        /**
         * How far kS and kV may miss the power really needed, percent. Only a rough check: kP makes up for most of a miss, and
         * step 5 checks the RPS itself against toleranceRps.
         */
        public double fitWarnPct = 3, fitFailPct = 10;
        /** How many times step 1 measures the motor. All passes are fitted together. */
        public int measurePasses = 2;
        /** The automatic kP search: how many kPs, and how many times each. */
        public int autoKpValues = 7, autoKpRepeats = 3;
        /** Start from the current constants: a finer kP search around theirs, and nobody sets kP by hand. */
        public boolean fineTune = false;
        /** Highest kP it tries, as a share of Model.highestKp. 2 is where the loop is calculated to go unstable. */
        public double autoKpTo = 2;
        /** Size of the target steps used to judge kP, as a share of main RPS. */
        public double kpStepShare = 0.1;
        /** By hand, the wheel stops after this long without a change. */
        public double byHandTimeoutS = 600;
        /** Shooter.goToRPS cannot command more than this. */
        public double shooterMaxRps = Double.POSITIVE_INFINITY;

        /** null = ready; else what to fix, in plain words. */
        public String problem() {
            List<String> p = new ArrayList<>();
            if (!(minRps >= 0 && mainRps >= 0 && maxTuneRps >= 0)) p.add("MIN_RPS, MAIN_RPS and MAX_TUNE_RPS cannot be negative (0 = automatic)");
            if (!(safeMaxRps >= MIN_SAFE_MAX_RPS)) p.add(f("SAFE_MAX_RPS must be set, to %.0f or more", MIN_SAFE_MAX_RPS));
            if (!(safeMargin >= 1.05 && safeMargin <= 3)) p.add("SAFE_MARGIN must be 1.05 to 3");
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
            if (!(rampPowerPerS >= 0.01 && rampPowerPerS <= 0.2)) p.add("RAMP_POWER_PER_S must be 0.01 to 0.2");
            if (!(startPower >= 0.1 && startPower <= 0.5)) p.add("START_POWER must be 0.1 to 0.5");
            if (!(stepShare >= 0.4 && stepShare <= 0.9)) p.add("STEP_SHARE must be 0.4 to 0.9");
            if (!(usablePower >= 0.3 && usablePower <= 1)) p.add("USABLE_POWER must be 0.3 to 1");
            if (!(lowestShare >= 0.1 && lowestShare <= 0.8)) p.add("LOWEST_SHARE must be 0.1 to 0.8");
            if (!(fitFailPct > 0 && fitWarnPct > 0)) p.add("FIT_WARN_PCT and FIT_FAIL_PCT must be above 0");
            if (!(measurePasses >= 1 && measurePasses <= 4)) p.add("MEASURE_PASSES must be 1 to 4");
            if (!(autoKpValues >= 3 && autoKpValues <= 40)) p.add("AUTO_KP_VALUES must be 3 to 40");
            if (!(autoKpRepeats >= 3 && autoKpRepeats <= 10)) p.add("AUTO_KP_REPEATS must be 3 to 10");
            if (!(autoKpTo >= 0.5 && autoKpTo <= 3)) p.add("AUTO_KP_TO must be 0.5 to 3");
            if (!(driveMps >= 0.1 && driveMps <= 4)) p.add("DRIVE_MPS must be 0.1 to 4");
            if (!(driveWeight >= 0 && driveWeight <= 1)) p.add("DRIVE_WEIGHT must be 0 to 1");
            if (!(kpStepShare >= 0.03 && kpStepShare <= 0.3)) p.add("KP_STEP_SHARE must be 0.03 to 0.3");
            if (!(byHandTimeoutS >= 10)) p.add("BY_HAND_TIMEOUT_S must be at least 10");
            if (!(countdownS >= 3)) p.add("COUNTDOWN_S must be at least 3");
            return p.isEmpty() ? null : String.join("; ", p);
        }

        /** Highest RPS the tuner may aim for. */
        double topRps() {
            return maxTuneRps > 0 ? maxTuneRps : Math.min(safeMaxRps / safeMargin, shooterMaxRps);
        }
    }

    public static class Model {
        public double ks, kV, kA;
        /** Response time, and the delay from a speed change to the power that answers it. */
        public double tauS, delayS;
        /** How old the hub's RPS reading is. */
        public double hubDelayS;
        /** Worst difference between the power the fit predicts and the power really needed, over the RPS range. */
        public double holdErrorPct;
        /** Largest difference in predicted power between two passes of the measurement. */
        public double repeatPct;

        /** Only a place to start by hand (SIMC rule): the person decides. */
        double suggestedKp() {
            return kA / (2 * delayS);
        }

        /** Half the kP where this delay is calculated to make the loop unstable (gain margin 2). The real wheel may allow more. */
        double highestKp() {
            return Math.PI / 4 * kA / delayS;
        }

        /**
         * The kA to use with this kP. While the target moves, the late RPS reading looks low by rate * delay even when the
         * wheel is exactly on target, so kP already adds kp * delay of the push kA is for. The full kA on top overshoots.
         */
        double drivingKa(double kp) {
            return Math.max(0, kA - kp * hubDelayS);
        }

        /** RPS per second available going up from this RPS at this battery voltage. */
        double accel(double rps, double volts) {
            return (1 / KMotor.voltageScale(volts) - ks - kV * rps) / kA;
        }

        /** RPS per second when coasting down through this RPS. */
        double decel(double rps) {
            return (ks + kV * rps) / kA;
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

        /** To another RPS the way it changes while driving: a little each loop, gently at both ends, fastest in the middle. */
        Profile drive(double rps, double peakRate) {
            double from = last(), start = end(), length = Math.PI / 2 * Math.abs(rps - from) / peakRate;
            for (int i = 1; i <= 20; i++) {
                points.add(new double[]{start + length * i / 20, from + (rps - from) * (1 - Math.cos(Math.PI * i / 20)) / 2});
            }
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
        boolean oscillating, slamming, hitFullPower;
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

        /**
         * rpsAt averaged over 100 ms either side. The loop's clock is off by 1 to 1.5 ms on the robot, which moves one rpsAt
         * by 0.4 RPS at 47 RPS: too much to hold against a 0.5 RPS tolerance.
         */
        double steadyRpsAt(double time) {
            double sum = 0;
            for (int i = -5; i <= 5; i++) sum += rpsAt(MathFunctions.clamp(time + i * HALF_WINDOW_S / 5, HALF_WINDOW_S, end() - HALF_WINDOW_S));
            return sum / 11;
        }

        /**
         * The rms error with 50 ms either side in place of 100, for choosing kP. The longer average hides fast shaking, so
         * in simulation it picked kPs that were 1.4 to 1.7 times too high.
         */
        double sharpRms(double from, double to) {
            double sum = 0;
            int n = 0;
            for (int i = 0; i < size(); i++) {
                double time = t.get(i);
                if (time < from || time > to || time < HALF_WINDOW_S || time > end() - HALF_WINDOW_S) continue;
                double error = (revsAt(time + 0.05) - revsAt(time - 0.05)) / 0.1 - target.get(i);
                sum += error * error;
                n++;
            }
            return Math.sqrt(sum / n);
        }

        /** Fills rms and worst error over [from, to]. */
        Trial score(double from, double to) {
            double sum = 0, worst = 0, recent = 0; // recent: sum of the errors in the last 100 ms, for the reason in steadyRpsAt
            int n = 0;
            List<double[]> errors = new ArrayList<>();
            for (int i = 0, first = 0; i < size(); i++) {
                double time = t.get(i);
                if (time < from || time > to || time < HALF_WINDOW_S || time > end() - HALF_WINDOW_S) continue;
                double error = rpsAt(time) - target.get(i);
                sum += error * error;
                n++;
                errors.add(new double[]{time, error});
                recent += error;
                while (time - errors.get(first)[0] > HALF_WINDOW_S) recent -= errors.get(first++)[1];
                if (time - errors.get(0)[0] >= 0.8 * HALF_WINDOW_S) worst = Math.max(worst, Math.abs(recent / (n - first)));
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

        /** Average change in motor power from one loop to the next. A few target steps barely move it. */
        double powerJump() {
            double sum = 0;
            for (int i = 1; i < size(); i++) sum += Math.abs(power.get(i) - power.get(i - 1));
            return size() < 2 ? 0 : sum / (size() - 1);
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
        /** RPS this motor holds at usablePower; NaN = the range was typed in, not measured. */
        public double usableRps = Double.NaN;
        public double trackUpRpsPerS = Double.NaN, trackDownRpsPerS = Double.NaN;
        /** power or error. */
        public String trackUpLimitedBy = "", trackDownLimitedBy = "";
        public double spinUpMs = Double.NaN, spinUpLimitMs = Double.NaN, spinUpGapMs = Double.NaN;
        /** Average error on the shared comparison test; NaN = not compared. */
        public double currentRms = Double.NaN, newRms = Double.NaN;
        /** Fine tuning: how far the current kS and kV are from this run's measurement, percent of power; NaN = not checked. */
        public double currentMissPct = Double.NaN;
        /** Average motor power and battery voltage while the new constants held main RPS; NaN = not reached. */
        public double holdPower = Double.NaN, holdVolts = Double.NaN;

        public boolean cutoffSuggested() {
            return model != null && spinUpGapMs > SPIN_UP_GAP_MS + 1000 * SPIN_UP_GAP_DELAYS * model.delayS;
        }

        /** Lines to paste into ShooterConfig; empty unless PASS. */
        public List<String> pasteLines() {
            if (!outcome.equals("PASS")) return Collections.emptyList();
            return lines(proposed);
        }

        static List<String> lines(Constants c) {
            return Arrays.asList(
                    f("public static double ks = %.6f;", c.ks),
                    f("public static double kV = %.6f;", c.kV),
                    f("public static double kp = %.6f;", c.kp),
                    f("public static double kA = %.6f;", c.kA));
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
    private static final String[] PHASES = {"COUNTDOWN", "MODEL", "KP", "KA", "SPINUP", "COMPARE", "BYHAND"};
    private int step = 0;
    private String doing = "Not started";
    private double shownTarget = 0;
    private String detail = ""; // extra words for a FAIL
    private boolean finished = false;
    private Constants byHand; // while a person is setting constants
    private Constants handStart; // where tuning by hand after the run begins
    private double lastCycleError = Double.NaN;
    private boolean targetLimited = false; // the driving target is outside the measured range
    private double swingingKp = Double.POSITIVE_INFINITY; // lowest kP seen swinging: it and anything higher are not accepted
    private Constants lastScored; // A waits for a score, or a bad kP could be accepted before it shows
    private boolean lastSlammed; // the last scored kP slammed the motor: a warning only, the person decides
    private final List<String> kpHistory = new ArrayList<>(); // newest first

    // Guard state
    private int motorAlone = 0; // 1 or 2 while that motor is checked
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
            if (settings.fineTune && !(current.valid() && current.kV > 0 && current.kp > 0)) {
                detail = "Fine tuning needs kV and kp in ShooterConfig. Press A alone for a full run";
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
        rig.log(f("event=settings mode=%s minRps=%.2f mainRps=%.2f maxTuneRps=%.2f safeMaxRps=%.2f toleranceRps=%.2f loopMs=%.0f battery=%.2f",
                settings.fineTune ? "fineTune" : "newFlywheel", settings.minRps, settings.mainRps, settings.maxTuneRps,
                settings.safeMaxRps, settings.toleranceRps, settings.matchLoopMs, rig.volts()));
        countdown();
        checkMotors();

        begin(1, "Measuring the motor (gives kS, kV and kA)");
        model = measureModel();
        result.model = model;

        Constants best;
        if (settings.fineTune) {
            Constants start = checkCurrent();
            begin(2, "Fine tuning kP around yours");
            // The same search as for a new wheel, stretched if needed so that the current kP can be chosen.
            best = autoKp(start, Math.min(current.kp, AUTO_KP_FROM * model.highestKp()),
                    Math.max(1.001 * KP_ROOM * current.kp, settings.autoKpTo * model.highestKp()), current.kp);
        } else {
            begin(2, "YOUR TURN: set kP");
            best = byHand(new Constants(model.ks, model.kV, 0, model.kA), false);
        }

        rig.load(false); // kA is the wheel's inertia, which balls behind the stopper do not change
        begin(3, "Driving (fitting kA)");
        best = chooseKa(best);
        track(best);

        begin(4, "Timing starts from a full stop");
        spinUp(best);

        rig.load(true);
        begin(5, "Comparing the new constants with the current ones");
        result.proposed = handStart = best;
        compare(best);
    }

    /**
     * Compares the current kS and kV with this run's. Close = the same wheel measured twice, so the average is better than
     * either. Far = the wheel has changed, and only the new measurement counts.
     */
    private Constants checkCurrent() {
        double miss = 0;
        for (double rps : new double[]{settings.minRps, settings.mainRps, settings.maxTuneRps}) {
            double power = model.ks + model.kV * rps;
            miss = Math.max(miss, 100 * Math.abs(current.ks + current.kV * rps - power) / power);
        }
        result.currentMissPct = miss;
        boolean same = miss <= settings.fitWarnPct;
        rig.log(f("event=currentCheck missPct=%.2f averaged=%b", miss, same));
        return same ? new Constants((model.ks + current.ks) / 2, (model.kV + current.kV) / 2, 0, 0) : new Constants(model.ks, model.kV, 0, 0);
    }

    private void countdown() {
        step = 0;
        limitTime(settings.countdownS + 5);
        resetGuard();
        double startS = seconds();
        while (seconds() - startS < settings.countdownS) {
            doing = f("KEEP CLEAR: the wheel spins up in %.0f s", Math.ceil(settings.countdownS - (seconds() - startS)));
            guard();
            rig.stop();
            rig.endLoop();
        }
    }

    /**
     * Each motor alone turns the wheel a few times. The first motor's encoder sees both, so it also shows if the second one is
     * dead or backwards. With both on, a backwards one would stall the pair and overheat them.
     */
    private void checkMotors() {
        rig.load(false);
        for (int motor = 1; motor <= 2; motor++) {
            doing = f("Checking motor %d of 2 alone", motor);
            waitUntilStill();
            motorAlone = motor;
            resetGuard();
            limitTime(10);
            double from = seconds();
            int start = rig.counts();
            while (rig.counts() - start < CHECK_REVS * settings.countsPerRev) {
                guard();
                double hub = rig.hubRps(), volts = rig.volts();
                int counts = rig.counts();
                // A little over START_POWER, so the guard, which looks at the power after voltage compensation, can say "stuck".
                rig.openLoopOne(motor, Math.min(1.3 * settings.startPower, CHECK_POWER_PER_S * (seconds() - from)));
                row("motor" + motor, hub, counts, volts, NONE);
                rig.endLoop();
            }
            guard();
            rig.log(f("event=motorCheck motor=%d ok=true seconds=%.2f", motor, seconds() - from));
        }
        motorAlone = 0;
        rig.stop();
    }

    /** Motors off until the counts have not changed for 0.3 s: a wheel still coasting would hide a dead second motor. */
    private void waitUntilStill() {
        limitTime(60);
        shownTarget = 0;
        double since = seconds();
        int counts = rig.counts();
        while (seconds() - since < 0.3) {
            guard();
            rig.stop();
            rig.endLoop();
            if (rig.counts() != counts) {
                counts = rig.counts();
                since = seconds();
            }
        }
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
        fail(reason, "");
    }

    private void fail(String reason, String why) {
        rig.stop(); // before anything else
        // Pressing Stop makes the hub answer 0 to a read under way, which looks like a broken encoder.
        boolean cancelled = rig.cancelled();
        detail = cancelled ? "" : why;
        throw new Stopped(cancelled ? "cancelled" : reason);
    }

    /** Called at the start of every loop of every step, before any power command. */
    private void guard() {
        if (rig.cancelled()) fail("cancelled");
        String load = rig.loadProblem();
        if (load != null) fail("intakeJam", load);
        long now = rig.nowNs();
        int counts = rig.counts();
        double hub = rig.hubRps();
        if (Math.abs(hub) > settings.safeMaxRps) fail("overspeed", f("Reached %.1f RPS", Math.abs(hub)));
        // Before the encoder checks: after a hung loop the counts can be unchanged, and that is not a bad encoder.
        if (now > deadlineNs) fail("timeout");
        maxCounts = Math.max(maxCounts, counts);
        if (maxCounts - counts >= 5) fail(motorAlone == 2 ? "motor2Reversed" : "encoderReversed"); // a flywheel never turns backwards
        // Stuck = powered but no new count. Counts that end at speed are a bad cable. A wheel at rest may just need more
        // power against friction, but not without limit, because an unplugged encoder hides the speed: a bare 6000 RPM
        // motor does about 100 RPS at full power.
        boolean wasTurning = rpsAtLastMove > 5;
        double allowed = wasTurning ? 0.1 : Math.min(settings.startPower, settings.topRps() / 100);
        if (counts != lastCounts || rig.lastPower() < allowed) {
            lastCounts = counts;
            lastMoveNs = now;
            rpsAtLastMove = hub;
        } else if (now - lastMoveNs > (wasTurning ? 150e6 : 700e6)) {
            if (motorAlone == 2 && !wasTurning) fail("motor2Stuck", f("It got up to %.0f%% power", 100 * rig.lastPower()));
            fail("encoderStuck", wasTurning ? "The counts stopped while the wheel was turning"
                    : f("The wheel never started, up to %.0f%% power. If you saw it turn, it is the encoder cable. If not, turn it by hand"
                    + " to feel for rubbing, then raise START_POWER%s", 100 * rig.lastPower(),
                    settings.topRps() / 100 < settings.startPower ? " and SAFE_MAX_RPS, which also limits it" : ""));
        }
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
        rig.row(f("%.1f,%s,%s,%.2f,%.3f,%d,%.4f,%.2f,%.6f,%.6f,%.6f,%.6f", seconds() * 1000, PHASES[step], trial, shownTarget, hub,
                counts, rig.lastPower(), volts, c.ks, c.kV, c.kp, c.kA));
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
        rig.log(f("event=trial phase=%s label=%s %s rmsRps=%.3f worstRps=%.3f oscillating=%b slamming=%b powerJump=%.3f fullPower=%b volts=%.2f",
                phase, t.label, t.constants.keys(), t.rmsRps, t.worstRps, t.oscillating, t.slamming, t.powerJump(), t.hitFullPower,
                t.restVolts));
    }

    // ---- Step 1: system identification ----

    private static final Constants NONE = new Constants(0, 0, 0, 0);

    private Trial hold(String label, double power, double seconds) {
        return record(new Trial(label, NONE, settings.countsPerRev), seconds, t -> 0, t -> rig.openLoop(power));
    }

    /**
     * Holds one power until the speed stops rising: a ramp alone is too short to warm the wheel. Compares 10 s averages,
     * after 5 s for the speed to arrive, and gives up waiting at 60 s.
     */
    private void warmUntilSteady(double power) {
        Trial t = new Trial("soak", NONE, settings.countsPerRev);
        double from = seconds(), mark = 5, before = Double.NaN;
        limitTime(62);
        while (seconds() - from < 60) {
            sample(t, from, power);
            if (t.end() - mark < 10) continue;
            double now = (t.revsAt(t.end()) - t.revsAt(mark)) / (t.end() - mark);
            if (Math.abs(now - before) < 0.0025 * now) break;
            before = now;
            mark = t.end();
        }
        guard(); // a loop that hung ends the while without a guard
    }

    private Model measureModel() {
        double cap = settings.topRps();
        // Friction drops as a cold wheel warms up (2026-12-23: 0.49 power for 14 RPS cold, 0.45 a minute later). Mixing the
        // two misses both, so the first ramp and the hold after it are not fitted: they warm it up and find the top power.
        rig.load(false);
        doing = f("Warming up the wheel (never above %.0f RPS)", cap);
        Trial warm = ramp("warmUp", 0, cap);
        double peak = warm.effectivePower(warm.size() - 1);
        doing = "Warming up until the speed stops changing (up to 1 minute)";
        warmUntilSteady(settings.stepShare * peak);

        rig.load(true); // from here on the wheel is measured as in a shot

        // Steady speed trails a rising ramp, so a share of its last power ends at or under the speed it reached.
        double minSpeed = Math.max(5, 0.2 * speedAtEnd(warm));
        List<Trial> all = new ArrayList<>();
        double[] low = {Double.MAX_VALUE, Double.MAX_VALUE}, high = {0, 0}; // power each pass predicts at 0.4 and 1 * cap
        for (int pass = 1; pass <= settings.measurePasses; pass++) {
            List<Trial> alone = new ArrayList<>();
            String name = f("Measuring the motor, pass %d of %d: ", pass, settings.measurePasses);
            if (pass > 1) step("settle", settings.stepShare * peak); // the last pass ended slow
            doing = name + "slow ramp down";
            Trial down = ramp("rampDown", settings.stepShare * peak, 0);
            alone.add(down);
            for (int i = 1; i <= 2; i++) {
                doing = name + f("sudden step %d of 2", i);
                // Long enough for a slow wheel; a fast one ends its step once the speed stops rising.
                alone.add(step("step" + i, settings.stepShare * peak));
                alone.add(step("stepDown" + i, 0.25 * peak));
            }
            doing = name + "slow ramp up";
            alone.add(ramp("rampUp", down.effectivePower(down.size() - 1), cap)); // from there, so the wheel keeps turning
            alone.add(step("slowDown", 0.25 * peak)); // the first check below is at the lowest RPS
            all.addAll(alone);
            double[] a = fitMotor(alone, minSpeed);
            rig.log(f("event=pass number=%d ks=%.6f kV=%.6f kA=%.6f", pass, a[0], a[1], a[2]));
            for (int i = 0; i < 2; i++) {
                double power = a[0] + a[1] * cap * (i == 0 ? 0.4 : 1);
                low[i] = Math.min(low[i], power);
                high[i] = Math.max(high[i], power);
            }
        }
        rig.stop(); // nothing may be powered while the fit runs
        double[] fit = fitMotor(all, minSpeed);
        if (!(fit[1] > 0 && fit[2] > 0)) { // also when NaN
            fail("poorFit", "The wheel did not respond like a flywheel");
        }
        Model m = new Model();
        m.ks = Math.max(0, fit[0]); // friction cannot push: slightly below 0 is measurement noise
        m.kV = fit[1];
        m.kA = fit[2];
        for (int i = 0; i < 2; i++) if (high[i] > 0) m.repeatPct = Math.max(m.repeatPct, 100 * (high[i] - low[i]) / high[i]);
        m.tauS = m.kA / m.kV;
        // How late the hub reports a speed (measured), one loop to act, half a loop held.
        double hubDelay = m.hubDelayS = hubDelayS(all);
        m.delayS = hubDelay + 1.5 * settings.matchLoopMs / 1000;
        rig.log(f("event=model ks=%.6f kV=%.6f kA=%.6f tauS=%.3f repeatPct=%.2f hubDelayS=%.3f suggestedKp=%.4f highestKp=%.4f",
                m.ks, m.kV, m.kA, m.tauS, m.repeatPct, hubDelay, m.suggestedKp(), m.highestKp()));
        fillRange(m, cap);
        checkModel(m);
        return m;
    }

    /** Changes the power slowly from one level: up until the wheel reaches stopRps or the power limit, down until it is slow. */
    private Trial ramp(String label, double fromPower, double stopRps) {
        boolean up = stopRps > 0;
        Trial t = new Trial(label, NONE, settings.countsPerRev);
        double from = seconds();
        limitTime(1.2 / settings.rampPowerPerS);
        while (true) {
            guard(); // before the exit below: a loop that hung must not count as a finished ramp
            double power = fromPower + (up ? 1 : -1) * settings.rampPowerPerS * (seconds() - from);
            // Automatic highest RPS leaves power spare for recovery; a typed one may need all of it.
            double limit = (settings.maxTuneRps > 0 ? 1 : settings.usablePower) / KMotor.voltageScale(rig.volts());
            if (up ? power >= limit || rig.hubRps() >= stopRps : power <= 0 || rig.hubRps() < 5) return t;
            sample(t, from, power);
        }
    }

    /** Jumps to a power and holds it until the speed has mostly stopped changing. */
    private Trial step(String label, double power) {
        Trial t = new Trial(label, NONE, settings.countsPerRev);
        double from = seconds(), checked = 0, before = Double.NaN;
        limitTime(17);
        while (seconds() - from < 15) {
            sample(t, from, power);
            if (seconds() - from - checked < 0.5) continue;
            checked = seconds() - from;
            double now = speedAtEnd(t);
            if (Math.abs(now - before) <= 0.05 * now) break; // = : friction may stop the wheel
            before = now;
        }
        guard();
        return t;
    }

    /** One open-loop loop, recorded. */
    private void sample(Trial t, double from, double power) {
        guard();
        double hub = rig.hubRps(), volts = rig.volts();
        int counts = rig.counts();
        double time = seconds() - from; // before the motor write, whose length varies
        shownTarget = 0;
        rig.openLoop(power);
        t.t.add(time);
        t.counts.add((double) counts);
        t.hub.add(hub);
        t.volts.add(volts);
        t.target.add(0.0);
        t.power.add(rig.lastPower());
        row(t.label, hub, counts, volts, NONE);
        rig.endLoop();
    }

    private static double speedAtEnd(Trial t) {
        return t.rpsAt(t.end() - HALF_WINDOW_S);
    }

    /**
     * Least squares of power = kS + kV * w + kA * dw/dt, integrated over 1 s windows:
     * area under the power = kS * time + kV * revolutions + kA * (speed change).
     * No acceleration is needed, so encoder noise cannot pull kA low the way it does when dw/dt is a measured slope.
     */
    static double[] fitMotor(List<Trial> trials, double minSpeed) {
        double[][] a = new double[3][4];
        for (Trial t : trials) {
            int n = t.size();
            double[] area = new double[n];
            for (int i = 1; i < n; i++) area[i] = area[i - 1] + t.effectivePower(i - 1) * (t.t.get(i) - t.t.get(i - 1));
            for (int i = 0, j = 0; i < n; i++) {
                double from = t.t.get(i);
                while (j < n && t.t.get(j) < from + 1) j++;
                if (j == n || t.t.get(j) > t.end() - HALF_WINDOW_S) break;
                if (from < HALF_WINDOW_S) continue;
                double to = t.t.get(j), before = t.rpsAt(from), after = t.rpsAt(to);
                if (Math.min(before, after) < minSpeed) continue; // friction is not constant near a standstill
                addRow(a, new double[]{to - from, t.revsAt(to) - t.revsAt(from), after - before}, area[j] - area[i]);
            }
        }
        return solve(a);
    }

    /** How far the hub RPS trails the true speed: the shift that makes the two agree best while the speed changes. */
    static double hubDelayS(List<Trial> trials) {
        double best = 0.05, least = Double.MAX_VALUE;
        for (double delay = 0; delay <= 0.12; delay += 0.005) {
            double sum = 0;
            for (Trial t : trials) {
                if (!t.label.startsWith("step")) continue; // the ramps change too slowly to show it
                for (int i = 0; i < t.size(); i++) {
                    double time = t.t.get(i);
                    if (time < 0.12 + HALF_WINDOW_S || time > t.end() - HALF_WINDOW_S) continue; // the same samples for every delay
                    double error = t.hub.get(i) - t.rpsAt(time - delay);
                    sum += error * error;
                }
            }
            if (sum < least) {
                least = sum;
                best = delay;
            }
        }
        return MathFunctions.clamp(best, 0.02, 0.1);
    }

    /** Fills in the RPS settings left at 0, from what this motor can do and SAFE_MAX_RPS allows. */
    private void fillRange(Model m, double cap) {
        double scale = KMotor.voltageScale(rig.volts());
        boolean measured = settings.minRps == 0 || settings.mainRps == 0 || settings.maxTuneRps == 0;
        double usable = (settings.usablePower / scale - m.ks) / m.kV;
        if (settings.maxTuneRps == 0) {
            if (usable < cap / 2) {
                fail("tooWeak", f("%.0f%% power only reaches %.0f RPS, SAFE_MAX_RPS allows %.0f", 100 * settings.usablePower, usable, cap));
            }
            settings.maxTuneRps = Math.min(usable, cap);
        }
        double most = (m.ks + m.kV * settings.maxTuneRps) * scale;
        if (most > 1) {
            fail("outOfTolerance", f("The motor cannot reach %.0f RPS: it would need %.0f%% power", settings.maxTuneRps, 100 * most));
        }
        if (settings.minRps == 0) {
            settings.minRps = settings.lowestShare * settings.maxTuneRps;
            if (settings.mainRps > 0) settings.minRps = Math.min(settings.minRps, 0.7 * settings.mainRps);
        }
        if (settings.mainRps == 0) settings.mainRps = (settings.minRps + settings.maxTuneRps) / 2;
        if (measured) {
            result.usableRps = usable;
            rig.log(f("event=range minRps=%.2f mainRps=%.2f maxTuneRps=%.2f usableRps=%.2f", settings.minRps,
                    settings.mainRps, settings.maxTuneRps, usable));
        }
        String problem = settings.problem();
        if (problem != null) fail("settings", problem);
    }

    /** Holds three speeds on kS and kV alone. This catches a wheel the straight-line model does not fit. */
    private void checkModel(Model m) {
        double[] targets = {settings.minRps, settings.mainRps, settings.maxTuneRps};
        Trial[] holds = new Trial[3];
        for (int i = 0; i < 3; i++) {
            doing = f("Checking kS and kV at %.0f RPS", targets[i]);
            double power = m.ks + m.kV * targets[i];
            holds[i] = hold("hold" + (int) Math.round(targets[i]), power, MathFunctions.clamp(3 * m.tauS, 2, 10));
            double steady = power / steadyKv(holds[i], m.tauS);
            m.holdErrorPct = Math.max(m.holdErrorPct, 100 * Math.abs(m.ks + m.kV * steady - power) / power);
        }
        checkSensor(holds);
        rig.log(f("event=modelCheck holdErrorPct=%.2f", m.holdErrorPct));
        if (m.holdErrorPct > settings.fitFailPct) {
            fail("poorFit", f("kS and kV miss the power really needed by %.1f%% somewhere in the RPS range", m.holdErrorPct));
        }
        if (m.holdErrorPct > settings.fitWarnPct) {
            rig.log(f("event=warning text=\"kS and kV miss by %.1f%% somewhere in the RPS range\"", m.holdErrorPct));
        }
    }

    /** The hub RPS must agree with the counts, within two of its steps, once the wheel is steady. */
    private void checkSensor(Trial[] holds) {
        double stepRps = 1 / (settings.countsPerRev * 0.05); // the hub counts over 50 ms
        for (Trial h : holds) {
            int bad = 0, n = 0;
            for (int i = 0; i < h.size(); i++) {
                double t = h.t.get(i);
                if (t < h.end() - 1 || t > h.end() - 2 * HALF_WINDOW_S) continue;
                n++;
                if (Math.abs(h.hub.get(i) - h.steadyRpsAt(t)) > 2 * stepRps) bad++;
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
    static double steadyKv(Trial h, double tau) {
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
        return Math.min(settings.kpStepShare * settings.mainRps, Math.min(settings.maxTuneRps - settings.mainRps, settings.mainRps - settings.minRps));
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

    /** Driving away from the Hive, back past the start, and home. The speed is what the distance table asks, if the motor can. */
    private Profile addDrive(Profile p) {
        double wanted = settings.tableSlopeRpsPerM * settings.driveMps, most = 1.6 * easyRate(); // easyRate is half of what the motor has
        double rate = wanted > 0 ? Math.min(wanted, most) : easyRate();
        double reach = Math.min(rate * 0.75, 0.9 * Math.min(settings.maxTuneRps - settings.mainRps, settings.mainRps - settings.minRps));
        return p.drive(settings.mainRps + reach, rate).drive(settings.mainRps - reach, rate).drive(settings.mainRps, rate).hold(0.3);
    }

    /** {jumps, driving, both}: rms errors, and their weighted geometric mean, so neither wins by having bigger numbers. */
    private double[] kpScore(Trial t, double segmentS) {
        double split = LEAD_S + 3 * segmentS, jumps = t.sharpRms(0, split), driving = t.sharpRms(split, t.end());
        double w = settings.driveWeight, both = Math.exp((1 - w) * Math.log(jumps) + w * Math.log(driving));
        t.score(0, t.end());
        return new double[]{jumps, driving, both};
    }

    /** Oscillation on each step of stepProfile. */
    private boolean oscillates(Trial t, double segmentS) {
        return t.swings(LEAD_S, LEAD_S + segmentS, false) || t.swings(LEAD_S + segmentS, LEAD_S + 2 * segmentS, true)
                || t.swings(LEAD_S + 2 * segmentS, LEAD_S + 3 * segmentS, false);
    }

    /**
     * Tries many kPs, each with its drivingKa, on the same jumps and driving as by hand, each several times. The order rotates, so battery drain and warming favor
     * none. A kP that swings or slams the motor ends the search upward.
     *
     * @param include a kP that must be among them; 0 = none
     */
    private Constants autoKp(Constants start, double from, double to, double include) {
        double segment = segmentS();
        Profile profile = addDrive(stepProfile(segment));
        int n = settings.autoKpValues, repeats = settings.autoKpRepeats, calm = n;
        double[] kp = new double[n];
        double[][] rms = new double[n][repeats];
        for (int i = 0; i < n; i++) {
            kp[i] = from * Math.pow(to / from, i / (n - 1.0));
        }
        if (include > 0) {
            int nearest = 0;
            for (int i = 1; i < n; i++) if (Math.abs(kp[i] - include) < Math.abs(kp[nearest] - include)) nearest = i;
            kp[nearest] = include;
        }
        for (int repeat = 0; repeat < repeats; repeat++) {
            for (int j = 0; j < n; j++) {
                int i = (j + repeat * n / repeats) % n;
                if (i >= calm) continue;
                doing = f("Automatic kP: round %d of %d, trying %.3f", repeat + 1, repeats, kp[i]);
                Trial t = trial("autoKp#" + (repeat + 1), new Constants(start.ks, start.kV, kp[i], model.drivingKa(kp[i])), profile);
                t.oscillating = oscillates(t, segment);
                t.slamming = t.powerJump() > SLAM_POWER_JUMP;
                logTrial("KP", t);
                rms[i][repeat] = kpScore(t, segment)[2];
                if (t.oscillating || t.slamming) calm = i;
            }
        }
        if (calm == 0) fail("oscillating", "RPS kept swinging at every kP that was tried");
        int roomy = calm;
        while (roomy > 1 && kp[roomy - 1] * KP_ROOM > kp[calm - 1]) roomy--;
        int pick = pickKp(rms, roomy);
        lastCycleError = average(rms[pick]);
        String line = f("Automatic: kP %.6f, average error %.2f RPS (jumps and driving). %s", kp[pick], lastCycleError,
                calm < n ? f("Shaking started at %.3f", kp[calm]) : f("No shaking up to %.3f", kp[n - 1]));
        kpHistory.add(0, line);
        if (kpHistory.size() > KP_HISTORY) kpHistory.remove(KP_HISTORY);
        rig.log(f("event=autoKp kp=%.6f rmsRps=%.3f calmUpTo=%.6f tried=%d", kp[pick], lastCycleError, kp[calm - 1], n));
        return new Constants(start.ks, start.kV, kp[pick], model.drivingKa(kp[pick]));
    }

    /** The highest of the first calm kPs that is as good as the best one: within KP_GIVE of it, and not clearly worse. */
    static int pickKp(double[][] rms, int calm) {
        int best = 0;
        for (int i = 1; i < calm; i++) if (average(rms[i]) < average(rms[best])) best = i;
        for (int i = calm - 1; i > best; i--) if (average(rms[i]) <= KP_GIVE * average(rms[best]) && !clearlyLower(rms[best], rms[i], rms[best].length == 3 ? T_3_PAIRS : T_4_PAIRS)) return i;
        return best;
    }

    /**
     * A person sets the constants while the target jumps, then slides like in driving, by itself. Each full cycle on the same constants is
     * scored and shown, so they see what a change did. Ends when they accept.
     *
     * @param all false = only kP can change (during the run); true = all four
     */
    private Constants byHand(Constants start, boolean all) {
        double suggested = model.suggestedKp(), segment = segmentS(), changedS = seconds();
        Profile profile = addDrive(stepProfile(segment));
        swingingKp = Double.POSITIVE_INFINITY;
        lastCycleError = Double.NaN;
        lastScored = null;
        kpHistory.clear();
        rig.startByHand(start, suggested);
        byHand = start;
        settle(settings.mainRps, byHand);
        while (true) {
            Constants scored = byHand;
            Trial t = new Trial("byHand", scored, settings.countsPerRev);
            t.restVolts = rig.volts();
            boolean accepted = false, switched = false, search = false;
            boolean driving = all && !Double.isNaN(rig.drivingTargetRps());
            double length = driving ? DRIVING_CYCLE_S : profile.end();
            limitTime(length + 2);
            double from = seconds();
            while (seconds() - from < length && !accepted && !search) {
                guard();
                if (seconds() - changedS > settings.byHandTimeoutS) {
                    fail("timeout", f("Nothing was changed or accepted for %.0f s", settings.byHandTimeoutS));
                }
                double time = seconds() - from, hub = rig.hubRps(), volts = rig.volts();
                int counts = rig.counts();
                Constants wanted = rig.byHand();
                if (!all) wanted = new Constants(start.ks, start.kV, wanted.kp, model.drivingKa(wanted.kp));
                if (!wanted.sameAs(byHand) && wanted.valid()) {
                    if (wanted.ks != byHand.ks || wanted.kV != byHand.kV || wanted.kA != byHand.kA) swingingKp = Double.POSITIVE_INFINITY;
                    byHand = wanted;
                    changedS = seconds();
                }
                search = !all && rig.autoKpPressed();
                accepted = rig.accepted() && byHand == lastScored && byHand.kp > 0 && byHand.kp < swingingKp; // with no kP the later checks can only fail
                double live = driving ? rig.drivingTargetRps() : Double.NaN;
                switched |= driving ? Double.isNaN(live) : all && !Double.isNaN(rig.drivingTargetRps());
                if (switched) break;
                shownTarget = driving ? MathFunctions.clamp(live, settings.minRps, settings.maxTuneRps) : profile.at(time);
                targetLimited = driving && shownTarget != live;
                rig.drive(shownTarget, byHand);
                t.t.add(time);
                t.counts.add((double) counts);
                t.hub.add(hub);
                t.volts.add(volts);
                t.target.add(shownTarget);
                t.power.add(rig.lastPower());
                row(t.label, hub, counts, volts, byHand);
                rig.endLoop();
            }
            guard();
            if (accepted) {
                handStart = byHand;
                byHand = null;
                rig.log(f("event=byHand %s suggestedKp=%.6f", handStart.keys(), suggested));
                return handStart;
            }
            if (search) {
                byHand = null; // no by-hand instructions on the screen meanwhile
                begin(2, "Finding kP automatically");
                Constants found = autoKp(start, AUTO_KP_FROM * model.highestKp(), settings.autoKpTo * model.highestKp(), 0);
                begin(2, "YOUR TURN: finish with this kP, or change it");
                rig.startByHand(found, suggested);
                byHand = lastScored = found; // already scored, so A works at once
                lastSlammed = false;
                settle(settings.mainRps, byHand);
                changedS = seconds();
                continue;
            }
            if (switched || scored != byHand) continue; // changed during the cycle: no fair score
            t.score(0, length);
            t.hitFullPower = t.powerLimited(0, length, true);
            // While the target moves, RPS changes are not swings: judge only when the robot stood still.
            boolean steady = Collections.max(t.target) - Collections.min(t.target) < 0.3;
            t.oscillating = driving ? steady && t.swings(0, length + 1, false) : oscillates(t, segment);
            t.slamming = t.powerJump() > SLAM_POWER_JUMP; // RPS can look steady while this happens
            if (t.oscillating) swingingKp = Math.min(swingingKp, scored.kp);
            lastSlammed = t.slamming;
            double[] score = driving ? null : kpScore(t, segment);
            lastCycleError = driving ? t.rmsRps : score[2];
            lastScored = scored;
            logTrial(PHASES[step], t);
            kpHistory.add(0, f("kP %.6f: error %s, %s", scored.kp,
                    driving ? f("%.2f RPS", t.rmsRps) : f("%.2f in jumps, %.2f driving", score[0], score[1]), t.oscillating ? "SWINGING: too high"
                    : t.slamming ? "motor SLAMMING on and off"
                    : driving ? f("worst %.2f, %s", t.worstRps, steady ? "standing still" : "target moving") : "steady"));
            if (kpHistory.size() > KP_HISTORY) kpHistory.remove(KP_HISTORY);
        }
    }

    /** A person is setting constants right now. */
    boolean isByHand() {
        return byHand != null;
    }

    /** The motor has been measured, so constants can be tuned by hand. */
    public boolean canTuneByHand() {
        return finished && result.model != null;
    }

    /**
     * After run(): all four constants by hand for as long as wanted. Blocking, and always ends with the motor off. Returns
     * the screen to show. What it ends with is not compared with the current constants.
     */
    public List<String> tuneByHand() {
        if (!canTuneByHand()) throw new IllegalStateException("run() has not measured the motor");
        Constants start = handStart != null ? handStart : new Constants(model.ks, model.kV, 0, 0);
        List<String> s = new ArrayList<>();
        finished = false;
        detail = "";
        try {
            countdown();
            rig.load(true);
            begin(6, "TUNE BY HAND: watch the graphs on Dashboard");
            Constants c = byHand(start, true);
            s.add("TUNED BY HAND: copy these 4 lines into ShooterConfig");
            s.add("");
            s.addAll(Result.lines(c));
            s.add("");
            s.add("These were not compared with your current constants");
            for (String line : Result.lines(c)) rig.log("event=byHandPaste line=\"" + line + "\"");
        } catch (Stopped e) {
            s.add("STOPPED: nothing was accepted");
            s.add(explain(e.getMessage()));
            if (!detail.isEmpty()) s.add(detail);
            rig.log("event=byHandStopped reason=" + e.getMessage());
        } finally {
            rig.stop();
            byHand = null;
            targetLimited = false;
            shownTarget = 0;
            finished = true;
        }
        return s;
    }

    /** Which part of the run this is, in one word. */
    public String stepName() {
        return PHASES[step];
    }

    /** Numbers to graph, this loop. */
    public Map<String, Double> graph() {
        Map<String, Double> g = new LinkedHashMap<>();
        double rps = rig.hubRps();
        g.put("targetRps", shownTarget);
        g.put("actualRps", rps);
        g.put("errorRps", shownTarget > 0 ? shownTarget - rps : 0);
        g.put("motorPower", rig.lastPower());
        g.put("batteryV", rig.volts());
        if (byHand != null) {
            g.put("kP", byHand.kp);
            g.put("powerFromKp", byHand.kp * (shownTarget - rps));
            if (!Double.isNaN(lastCycleError)) g.put("lastCycleErrorRps", lastCycleError);
        }
        return g;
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

    /**
     * Drives with five shares of the measured kA. Squared error against kA is a parabola, so a parabola through all the
     * tests finds the bottom better than any single one. kA stays 0 if it does not clearly help.
     */
    private Constants chooseKa(Constants c) {
        Profile profile = addDrive(new Profile(settings.mainRps).hold(LEAD_S));
        double[] shares = {0, 0.25, 0.5, 0.75, 1};
        int n = shares.length, repeats = 4;
        List<double[]> points = new ArrayList<>();
        for (int repeat = 0; repeat < repeats; repeat++) {
            for (int j = 0; j < n; j++) {
                int i = (j + repeat) % n; // a different order each round, so a draining battery is fair to all
                doing = f("Driving with different kA (test %d of %d)", repeat * n + j + 1, n * repeats);
                Trial t = trial(f("kA%.2fx#%d", shares[i], repeat + 1), new Constants(c.ks, c.kV, c.kp, shares[i] * model.kA), profile);
                logTrial("KA", t);
                points.add(new double[]{shares[i], t.rmsRps * t.rmsRps}); // not the worst error: that is one noisy reading
            }
        }
        double[] parabola = parabola(points);
        double share = MathFunctions.clamp(parabola[0], 0, 1);
        boolean helps = share > 0 && parabola[1] > T_KA;
        rig.log(f("event=kA bestShare=%.3f expectedShare=%.3f helps=%b", share, model.drivingKa(c.kp) / model.kA, helps));
        return new Constants(c.ks, c.kV, c.kp, helps ? share * model.kA : 0);
    }

    /**
     * Least squares y = a + b x + c x^2 through {x, y}. Returns the x of its bottom (of the lowest point if it has none), and
     * how surely y falls when x leaves 0: -b over its standard error.
     */
    static double[] parabola(List<double[]> points) {
        int n = points.size();
        double x = 0, xx = 0, y = 0;
        for (double[] p : points) {
            x += p[0] / n;
            xx += p[0] * p[0] / n;
            y += p[1] / n;
        }
        double[] lowest = points.get(0);
        double uu = 0, uv = 0, vv = 0, uy = 0, vy = 0;
        for (double[] p : points) {
            double u = p[0] - x, v = p[0] * p[0] - xx;
            uu += u * u;
            uv += u * v;
            vv += v * v;
            uy += u * p[1];
            vy += v * p[1];
            if (p[1] < lowest[1]) lowest = p;
        }
        double d = uu * vv - uv * uv, b = (uy * vv - vy * uv) / d, c = (vy * uu - uy * uv) / d, squares = 0;
        for (double[] p : points) squares += Math.pow(p[1] - y - b * (p[0] - x) - c * (p[0] * p[0] - xx), 2);
        return new double[]{c > 0 ? -b / (2 * c) : lowest[0], -b / Math.sqrt(squares / (n - 3) * vv / d)};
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
                fail("outOfTolerance", f("The wheel did not settle at %.0f RPS from a full stop. If it was swinging, use a lower kP. If it was slow to get there, a higher one", main));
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
            if (Math.abs(t.steadyRpsAt(t.t.get(i)) - targetRps) > settings.toleranceRps) {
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
        boolean haveCurrent = current.kV > 0;
        String[] newProblem = limitsProblem("new", proposed);
        if (newProblem != null) fail(newProblem[0], newProblem[1]);
        if (!haveCurrent) {
            rig.log("event=compare currentRms=unset newRms=unset pairs=0 clearlyBetter=true");
            result.outcome = "PASS";
            return;
        }
        String[] currentProblem = limitsProblem("current", current);

        double segment = segmentS();
        Profile profile = addDrive(stepProfile(segment));
        double[] old = new double[4], fresh = new double[4];
        int[] done = {0, 0};
        for (int i = 0; i < 8; i++) {
            boolean isNew = i % 4 == 1 || i % 4 == 2; // current, new, new, current: battery drain cancels
            doing = f("Comparing current and new constants: test %d of 8", i + 1);
            int n = done[isNew ? 1 : 0]++;
            Trial t = trial((isNew ? "new#" : "current#") + (n + 1), isNew ? proposed : current, profile);
            t.oscillating = oscillates(t, segment);
            logTrial("COMPARE", t);
            if (isNew && t.oscillating) fail("oscillating", "It happened in the final comparison");
            (isNew ? fresh : old)[n] = kpScore(t, segment)[2];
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
            if (who.equals("new") && rps == settings.mainRps) {
                result.holdPower = t.power.stream().mapToDouble(p -> p).average().orElse(Double.NaN);
                result.holdVolts = t.volts.stream().mapToDouble(v -> v).average().orElse(Double.NaN);
                rig.log(f("event=exponentPoint rps=%.2f power=%.4f volts=%.3f", rps, result.holdPower, result.holdVolts));
            }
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
            s.add(step == 0 || step == 6 ? doing : f("STEP %d of 5: %s", step, doing));
            if (byHand != null) {
                s.add(f("kP = %.6f   (calculated for this wheel: start at %.3f, shaking expected near %.3f)", byHand.kp, model.suggestedKp(), 2 * model.highestKp()));
                if (step == 6) s.add(f("kS = %.6f  kV = %.6f  kA = %.6f", byHand.ks, byHand.kV, byHand.kA));
                s.add(step == 6 ? "Dpad changes kP. Dashboard changes all: HAND_KS, HAND_KV, HAND_KP, HAND_KA"
                        : "Dpad up/down: big change.  Right/left: small change.  Or HAND_KP on Dashboard");
                if (step == 2) s.add(f("Press Y to find kP automatically (up to %d tests, a few minutes)", settings.autoKpValues * settings.autoKpRepeats));
                if (targetLimited) s.add(f("Target is held inside %.0f to %.0f RPS, the range this run measured", settings.minRps, settings.maxTuneRps));
                s.add("Raise kP while the error clearly drops, then stop. If it says SWINGING, lower it.");
                if (byHand.kp > 1.001 * model.highestKp()) s.add("High kP: listen for the motor shaking. The error can look better than it is");
                s.add(byHand.kp <= 0 ? "A works once kP is above 0"
                        : byHand.kp >= swingingKp ? f("A will not accept this: kP %.6f was SWINGING. Go lower", swingingKp)
                        : byHand != lastScored ? "Wait for the score of this kP (a few seconds)" : lastSlammed ? "The motor is SLAMMING on and off: hard on the motor and battery. Press A only if the error is clearly lower than at a smaller kP"
                        : "Press A when you are happy with it");
            }
            s.add("Press B to stop");
            s.add("");
            if (byHand != null) {
                s.addAll(kpHistory.isEmpty() ? Collections.singletonList("Testing this kP...") : kpHistory);
                s.add("");
            }
            s.add(shownTarget > 0 ? f("Target %.1f RPS,  actual %.1f RPS", shownTarget, rig.hubRps()) : f("Actual %.1f RPS", rig.hubRps()));
            s.add(f("Power of each motor %.0f%%,  battery %.1f V", 100 * rig.lastPower(), rig.volts()));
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
            s.add("PASS: copy these 4 lines into ShooterConfig");
            s.add("");
            s.addAll(result.pasteLines());
            if (result.proposed.kA == 0) s.add("(kA is 0 because it did not clearly help)");
            else s.add(f("kA is %.0f%% of what the wheel alone needs: kP does the rest. If you change kP later, run this again",
                    100 * result.proposed.kA / model.kA));
        } else {
            s.add("KEEP CURRENT: your constants are already as good. Change nothing.");
        }
        s.add("");
        s.add("HOW GOOD IT IS");
        if (!Double.isNaN(result.currentMissPct)) {
            s.add(result.currentMissPct <= settings.fitWarnPct
                    ? f("CHECKED: your kS and kV still match this wheel, within %.1f%% power", result.currentMissPct)
                    : f("CHANGED: your kS and kV are off by %.1f%% power. Check for rubbing, or a new wheel or motor", result.currentMissPct));
        }
        s.add(f("Tuned from %.0f to %.0f RPS, mostly at %.0f", settings.minRps, settings.maxTuneRps, settings.mainRps));
        if (!Double.isNaN(result.usableRps)) {
            s.add(f("The motors can hold about %.0f RPS and still have power to recover%s", result.usableRps,
                    result.usableRps > settings.maxTuneRps * 1.05 ? f(" (SAFE_MAX_RPS %.0f kept this run lower)", settings.safeMaxRps) : ""));
        }
        s.add(Double.isNaN(result.currentRms) ? "No current constants to compare with"
                : f("Error on the same test (jumps and driving): current %.2f RPS, new %.2f RPS", result.currentRms, result.newRms));
        s.add(f("Spin-up: 0 to %.0f RPS in %.2f s (the motors' limit is %.2f s)", settings.mainRps, result.spinUpMs / 1000,
                result.spinUpLimitMs / 1000));
        if (result.cutoffSuggested()) s.add("Spin-up is slower than it should be: a learned cutoff may be worth adding");
        s.add(f("For the voltage exponent: held %.1f RPS with power %.4f at %.2f V", settings.mainRps, result.holdPower, result.holdVolts));
        s.add(trackLine("Target rising", result.trackUpRpsPerS, result.trackUpLimitedBy));
        s.add(trackLine("Target falling", result.trackDownRpsPerS, result.trackDownLimitedBy));
        if (settings.measurePasses > 1) {
            s.add(f("Measured %d times: the passes agree within %.1f%%%s", settings.measurePasses, model.repeatPct,
                    model.repeatPct > settings.fitWarnPct ? ". That is a lot: check for rubbing, then rerun" : ""));
        }
        if (model.holdErrorPct > settings.fitWarnPct) {
            s.add(f("Note: kS and kV miss the power needed by up to %.1f%%", model.holdErrorPct));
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
            case "intakeJam": return "The intake stalled against the balls, so it was turned off.";
            case "encoderStuck": return "The motors had power but the encoder did not move. Check motor 1's encoder cable and that the wheel turns freely.";
            case "encoderReversed": return "The encoder counted backwards. Flip ShooterConfig.SHOOTER_MOTOR_DIRECTION or check the wiring.";
            case "motor2Reversed": return "Motor 2 turns the wheel backwards, against motor 1. Flip ShooterConfig.SHOOTER_MOTOR_2_DIRECTION. Do not run the shooter before that.";
            case "motor2Stuck": return "Motor 1 turns the wheel, but motor 2 alone does not. Check motor 2's power cable, its port in the robot configuration, and its chain.";
            case "tooWeak": return "The motors are too weak or the wheel too stiff. Check for rubbing and the battery.";
            case "timeout": return "A test took too long. Check that the wheel spins and stops freely.";
            case "sensorNoise": return "The RPS sensor is too jumpy to tune with. Check the encoder cable and COUNTS_PER_REV.";
            case "poorFit": return "The wheel did not behave predictably. Check for rubbing, a loose wheel or a slipping belt.";
            case "outOfTolerance": return "The wheel could not hold the RPS it was asked for.";
            case "oscillating": return "The RPS kept swinging up and down. Run again with a lower kP.";
            default: return "Something went wrong.";
        }
    }

    /** '.' decimals in every locale: the lines get pasted into Java. */
    private static String f(String format, Object... args) {
        return String.format(Locale.US, format, args);
    }
}
