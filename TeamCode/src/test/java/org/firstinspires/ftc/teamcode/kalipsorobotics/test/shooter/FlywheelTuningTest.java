package org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter.FlywheelTuning.Constants;
import org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter.FlywheelTuning.Result;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KMotor;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/** Runs the real tuning sequence on simulated wheels whose true constants are known. No numbers from any real robot. */
public class FlywheelTuningTest {
    private static final int WHEELS = 100;
    private static final Constants UNSET = new Constants(0, 0, 0, 0);

    /** First-order wheel with friction, battery sag, a 28-count encoder, 50 ms hub velocity and one loop of power delay. */
    public static class SimRig implements FlywheelTuning.Rig {
        static final int HUB_MS = 50, CPR = 28;
        int loopMs = 20;
        public final double k, tau;
        final double friction, batteryV, sagV;
        final Random random;

        public double w = 0;
        double revs;
        double motorPower = 0, nextPower = 0;
        public long ms = 0;
        private double countsAtHub = 0, hub = 0;
        private final Shooter.TargetRate rate = new Shooter.TargetRate();
        private double sensedVolts;

        // Faults, active from faultMs on
        String fault = "";
        long faultMs = Long.MAX_VALUE;
        double frozenRevs = Double.NaN, reversedAt = Double.NaN;
        boolean ignoreKa = false;
        double squareFriction = 0;

        final List<String> commands = new ArrayList<>(), events = new ArrayList<>();
        final List<Double> trueRps = new ArrayList<>(); // one per ms
        double maxPower = 0;

        // The person at the kP step
        double kpShare = 1; // of the suggestion
        int patienceLoops = 20;
        final List<Double> kpUsed = new ArrayList<>();

        SimRig(double k, double tau, double friction, double batteryV, double sagV, long seed) {
            this.k = k;
            this.tau = tau;
            this.friction = friction;
            this.batteryV = batteryV;
            this.sagV = sagV;
            random = new Random(seed);
            revs = random.nextDouble();
            sensedVolts = batteryV;
        }

        public static SimRig random(long seed) {
            Random r = new Random(seed * 7919);
            return new SimRig(55 + 35 * r.nextDouble(), 0.3 * Math.pow(10, r.nextDouble()), 0.01 * r.nextDouble(),
                    12.3 + r.nextDouble(), 0.6 * r.nextDouble(), seed);
        }

        boolean faulty(String name) {
            return fault.equals(name) && ms >= faultMs;
        }

        double trueVolts() {
            return (faulty("lowBattery") ? 10.5 : batteryV) - sagV * motorPower - 0.001 * ms / 1000;
        }

        void step() {
            double u = motorPower * trueVolts() / 12;
            double drive = k * (u - (w > 0 ? friction : Math.min(friction, u)) - squareFriction * w * w);
            w = Math.max(0, w + 0.001 / tau * (drive - w));
            revs += w * 0.001;
            ms++;
            trueRps.add(w);
            if (ms % HUB_MS == 0) {
                double now = counts();
                hub = (now - countsAtHub) / CPR / (HUB_MS / 1000.0);
                countsAtHub = now;
            }
        }

        @Override public long nowNs() { return ms * 1_000_000L; }

        @Override public int counts() {
            if (faulty("encoderStuck")) {
                if (Double.isNaN(frozenRevs)) frozenRevs = revs;
                return (int) Math.floor(frozenRevs * CPR);
            }
            if (faulty("encoderReversed")) {
                if (Double.isNaN(reversedAt)) reversedAt = revs;
                return (int) Math.floor((2 * reversedAt - revs) * CPR);
            }
            return (int) Math.floor(revs * CPR);
        }

        @Override public double hubRps() { return faulty("overspeed") ? 200 : hub; }

        @Override public double volts() { return sensedVolts; }

        Constants typed; // null = the start constants with kpShare of the suggested kP

        @Override public void startByHand(Constants start, double suggestedKp) {
            handFromMs = ms;
            wanted = new Constants(start.ks, start.kf, kpShare * suggestedKp, start.kA);
        }

        java.util.function.DoubleUnaryOperator driving = null; // target RPS over seconds since the hand step began
        long handFromMs = 0;

        @Override public double drivingTargetRps() {
            return driving == null ? Double.NaN : driving.applyAsDouble((ms - handFromMs) / 1000.0);
        }

        private Constants wanted;

        @Override public Constants byHand() { return typed != null ? typed : wanted; }

        @Override public boolean accepted() { return patienceLoops-- <= 0; }

        @Override public boolean cancelled() { return faulty("cancelled"); }

        @Override public void drive(double target, Constants c) {
            commands.add("drive");
            kpUsed.add(c.kp);
            double r = rate.update(nowNs(), target);
            nextPower = KMotor.shapePower((target > 0 ? c.ks : 0) + c.kf * target + c.kp * (target - hubRps()) + (ignoreKa ? 0 : c.kA * r), volts());
        }

        @Override public void openLoop(double power) {
            commands.add("openLoop");
            nextPower = KMotor.shapePower(power, volts());
        }

        @Override public void stop() {
            commands.add("stop");
            nextPower = 0;
            rate.reset();
        }

        @Override public double lastPower() { return nextPower; }

        @Override public void endLoop() {
            double commanded = nextPower;
            maxPower = Math.max(maxPower, commanded);
            for (int i = 0; i < loopMs && !faulty("timeout"); i++) step();
            if (faulty("timeout")) ms += 60_000; // the loop hung
            motorPower = commanded; // acts one loop late
            sensedVolts = Math.round((trueVolts() + 0.02 * random.nextGaussian()) * 100) / 100.0;
        }

        @Override public void log(String event) { events.add(event); }

        @Override public void row(String csv) { }

        /** Steady 12 V power per RPS, all friction included: what kf should be when ks is 0. */
        public double trueKf(double rps) {
            return (rps / k + friction + squareFriction * rps * rps) / rps;
        }

        String event(String name) {
            String found = null;
            for (String e : events) if (e.startsWith("event=" + name + " ")) found = e;
            return found;
        }

        int countEvents(String name) {
            int n = 0;
            for (String e : events) if (e.startsWith("event=" + name + " ")) n++;
            return n;
        }
    }

    private static FlywheelTuning.Settings settings() {
        FlywheelTuning.Settings s = new FlywheelTuning.Settings();
        s.minRps = 20;
        s.mainRps = 35;
        s.maxTuneRps = 44;
        s.safeMaxRps = 60;
        return s;
    }

    private static SimRig wheel() {
        return new SimRig(70, 1.0, 0.005, 12.8, 0.4, 1);
    }

    private static Result run(SimRig rig, Constants current) {
        return new FlywheelTuning(settings(), current, rig).run();
    }

    private static double percentile(double[] values, double p) {
        double[] sorted = values.clone();
        Arrays.sort(sorted);
        return sorted[(int) Math.min(sorted.length - 1, Math.floor(p * sorted.length))];
    }

    // ---- The simulator and the scoring themselves ----

    @Test
    public void simulatedHubReadsTheTrueSpeed() {
        SimRig rig = new SimRig(70, 0.5, 0, 12, 0, 3);
        double hub = 0, truth = 0;
        for (int i = 0; i < 700; i++) {
            rig.openLoop(0.5);
            rig.endLoop();
            if (i >= 400) {
                hub += rig.hubRps();
                truth += rig.w;
            }
        }
        assertEquals(1, hub / truth, 0.005);
    }

    @Test
    public void scoringHasNoDelayAndMatchesTheTrueError() {
        FlywheelTuning.Trial t = new FlywheelTuning.Trial("x", UNSET, 28);
        double revs = 0, sum = 0;
        int n = 0;
        for (int ms = 0; ms <= 4000; ms++) {
            double rps = 35 + 2 * Math.sin(2 * Math.PI * ms / 2000.0);
            if (ms % 20 == 0) {
                t.t.add(ms / 1000.0);
                t.counts.add(Math.floor(revs * 28));
                t.target.add(35.0);
                if (ms >= 100 && ms <= 3900) {
                    sum += (rps - 35) * (rps - 35);
                    n++;
                }
            }
            revs += rps / 1000;
        }
        t.score(0, 4);
        assertEquals(Math.sqrt(sum / n), t.rmsRps, 0.1);
        assertEquals("peak is where it really was", 37, t.rpsAt(0.5), 0.25);
        // Falling through 35 and rising through 35: a delay would read one high and the other low.
        assertEquals("fastest change reads no delay", 0, t.rpsAt(1.0) - t.rpsAt(2.0), 0.3);
    }

    // ---- Story 1: constants ----

    @Test
    public void findsTrueConstantsAndAGoodKpSuggestionOnManyWheels() {
        int suggested = 0, ksGood = 0, kfGood = 0, kaGood = 0, passed = 0;
        double[] excess = new double[WHEELS], gap = new double[WHEELS], seconds = new double[WHEELS];
        StringBuilder bad = new StringBuilder();
        for (int i = 0; i < WHEELS; i++) {
            SimRig rig = SimRig.random(i + 1);
            Result r = run(rig, UNSET);
            seconds[i] = rig.ms / 1000.0;
            if (!r.outcome.equals("PASS")) {
                bad.append(i + 1).append(':').append(r.reason).append(' ').append(rig.event("model")).append('\n');
                excess[i] = gap[i] = 9;
                continue;
            }
            passed++;
            if (Math.abs(r.model.ks - rig.friction) < 0.004) ksGood++;
            if (Math.abs(r.model.kf * rig.k - 1) < 0.01) kfGood++;
            if (Math.abs(r.model.kA / (rig.tau / rig.k) - 1) < 0.05) kaGood++;
            excess[i] = excessError(i + 1, r.proposed);
            gap[i] = r.spinUpGapMs;
            if (r.cutoffSuggested()) suggested++;
        }
        String report = String.format(Locale.US, "passed %d, ks within 0.004: %d, kf within 1%%: %d, kA within 5%%: %d, suggested kP error above best: median %.1f%% p90 %.1f%%, "
                        + "gap ms median %.0f p90 %.0f, run s median %.0f max %.0f%n%s", passed, ksGood, kfGood, kaGood, 100 * percentile(excess, 0.5),
                100 * percentile(excess, 0.9), percentile(gap, 0.5), percentile(gap, 0.9), percentile(seconds, 0.5), percentile(seconds, 1), bad);
        System.out.println(report + "cutoff suggested " + suggested);
        assertTrue("a cutoff does not help these wheels, suggested on " + suggested, suggested <= 5);
        assertTrue(report, passed >= 95 && ksGood >= 95 && kfGood >= 95 && kaGood >= 95);
        assertTrue(report, percentile(excess, 0.5) <= 0.05 && percentile(excess, 0.9) <= 0.12);
    }

    /** How much worse the chosen kP's true RMS error is than the best kP of a dense sweep, on the same steps. */
    private static double excessError(long wheel, Constants c) {
        double best = Double.POSITIVE_INFINITY;
        for (double m = 0.25; m <= 4; m *= 1.15) {
            best = Math.min(best, trueStepError(wheel, new Constants(c.ks, c.kf, c.kp * m, 0)));
        }
        return trueStepError(wheel, new Constants(c.ks, c.kf, c.kp, 0)) / best - 1;
    }

    private static double trueStepError(long wheel, Constants c) {
        double total = 0;
        for (int run = 0; run < 4; run++) {
            SimRig rig = SimRig.random(wheel);
            rig.w = 35;
            rig.revs += 0.27 * run;
            int start = 0;
            for (int i = 0; i < 260; i++) { // 1 s to settle, then 1.4 s at each step
                double target = i < 50 ? 35 : i < 120 ? 38.5 : i < 190 ? 31.5 : 35;
                rig.drive(target, c);
                rig.endLoop();
                if (i >= 50) {
                    for (int j = start; j < rig.trueRps.size(); j++) total += Math.pow(rig.trueRps.get(j) - target, 2);
                }
                start = rig.trueRps.size();
            }
        }
        return Math.sqrt(total / 4 / 4200);
    }

    @Test
    public void wheelThatTheModelCannotFitIsRejected() {
        SimRig rig = new SimRig(75, 1, 0.005, 12.8, 0.4, 1);
        rig.squareFriction = 0.00008;
        Result r = run(rig, UNSET);
        assertEquals("FAIL", r.outcome);
        assertEquals("poorFit", r.reason);
        assertTrue(r.model == null && rig.countEvents("paste") == 0);
    }

    @Test
    public void noisySensorIsRejected() {
        SimRig rig = new SimRig(70, 1, 0.005, 12.8, 0.4, 1) {
            @Override public double hubRps() { return super.hubRps() + (random.nextInt(5) == 0 ? 6 * random.nextDouble() - 3 : 0); }
        };
        assertEquals("sensorNoise", run(rig, UNSET).reason);
    }

    @Test
    public void unreachableTargetFailsWithoutConstants() {
        SimRig rig = new SimRig(40, 1, 0.005, 12.5, 0.4, 1); // 44 RPS needs more than full power
        Result r = run(rig, UNSET);
        assertEquals("outOfTolerance", r.reason);
        assertNoConstants(rig);
    }

    @Test
    public void passWhenCurrentIsPoorKeepWhenItIsAsGood() {
        SimRig first = wheel();
        Constants tuned = run(first, UNSET).proposed;
        int kept = 0;
        for (int seed = 10; seed < 20; seed++) {
            SimRig same = new SimRig(70, 1.0, 0.005, 12.8, 0.4, seed);
            Result r = run(same, tuned);
            assertNotNull(r.reason, r.proposed);
            if (r.outcome.equals("KEEP_CURRENT")) {
                kept++;
                assertEquals(0, same.countEvents("paste"));
            }
        }
        assertTrue("kept " + kept + " of 10", kept >= 8); // the 5% test may rarely call luck an improvement

        assertEquals("out of tolerance", "PASS", run(wheel(), new Constants(tuned.ks, tuned.kf * 1.3, tuned.kp, 0)).outcome);
        assertEquals("slow to respond", "PASS", run(wheel(), new Constants(tuned.ks, tuned.kf, tuned.kp * 0.15, 0)).outcome);
    }

    @Test
    public void onlyThePersonChoosesKp() {
        SimRig rig = wheel();
        rig.kpShare = 0.6;
        Result r = run(rig, UNSET);
        assertEquals("PASS", r.outcome);
        assertEquals(0.6 * r.model.suggestedKp(), r.proposed.kp, 1e-9);
        for (double kp : rig.kpUsed) assertTrue("tried " + kp, kp == 0 || kp == r.proposed.kp);
    }

    @Test
    public void eachKpIsScoredAndSwingingIsNamed() {
        SimRig rig = wheel();
        rig.patienceLoops = 1500; // from then on A is pressed every loop
        rig.kpShare = 5; // far too high
        Result r = run(rig, UNSET);
        assertNull("a swinging kP is never accepted", rig.event("byHand"));
        assertTrue("scored cycles", rig.events.stream().filter(e -> e.startsWith("event=trial phase=KP")).count() >= 2);
        assertTrue(rig.events.stream().anyMatch(e -> e.startsWith("event=trial phase=KP") && e.contains("oscillating=true")));
        assertEquals("FAIL", r.outcome);
        assertNoConstants(rig);
    }

    @Test
    public void wheelStopsWhenNobodyAcceptsAKp() {
        SimRig rig = wheel();
        rig.patienceLoops = Integer.MAX_VALUE;
        assertEquals("timeout", run(rig, UNSET).reason);
        assertEquals("stop", rig.commands.get(rig.commands.size() - 1));
        assertTrue(rig.ms < 700_000);
    }

    @Test
    public void afterTheRunAllFourCanBeSetByHand() {
        SimRig rig = wheel();
        FlywheelTuning tuning = new FlywheelTuning(settings(), UNSET, rig);
        assertFalse("nothing measured yet", tuning.canTuneByHand());
        Result r = tuning.run();
        Constants p = r.proposed;
        rig.typed = new Constants(p.ks + 0.001, p.kf * 1.01, p.kp * 0.9, p.kA * 0.5);
        rig.patienceLoops = 1500;
        String screen = String.join("\n", tuning.tuneByHand());
        assertTrue(screen, screen.contains(String.format(Locale.US, "kf = %.5f;", rig.typed.kf))
                && screen.contains(String.format(Locale.US, "kA = %.5f;", rig.typed.kA)));
        assertEquals("stop", rig.commands.get(rig.commands.size() - 1));
        assertTrue(rig.events.stream().anyMatch(e -> e.startsWith("event=trial phase=BYHAND")));
    }

    @Test
    public void drivingTargetIsFollowedWithinTheMeasuredRange() {
        SimRig rig = wheel();
        FlywheelTuning tuning = new FlywheelTuning(settings(), UNSET, rig);
        tuning.run();
        rig.driving = t -> 35 + 5 * Math.sin(0.5 * t); // up to 2.5 RPS per second: gentle driving
        rig.patienceLoops = 1500;
        rig.events.clear();
        assertTrue(String.join("\n", tuning.tuneByHand()).contains("TUNED BY HAND"));
        int cycles = 0;
        for (String e : rig.events) {
            if (!e.startsWith("event=trial phase=BYHAND")) continue;
            cycles++;
            double worst = Double.parseDouble(e.replaceAll(".*worstRps=([0-9.]+).*", "$1"));
            if (cycles > 1) assertTrue(e, worst < 1); // the first one still comes from main RPS
            assertTrue(e, e.contains("oscillating=false"));
        }
        assertTrue("cycles " + cycles, cycles >= 5);

        rig = wheel();
        tuning = new FlywheelTuning(settings(), UNSET, rig);
        tuning.run();
        rig.driving = t -> 80; // a table entry above everything measured
        rig.patienceLoops = 500;
        int from = rig.trueRps.size();
        tuning.tuneByHand();
        double top = 0;
        for (double w : rig.trueRps.subList(from, rig.trueRps.size())) top = Math.max(top, w);
        assertTrue("reached " + top, top > 43 && top < 48);
    }

    @Test
    public void nonsenseTypedByHandIsIgnoredAndFaultsStillStop() {
        SimRig rig = wheel();
        FlywheelTuning tuning = new FlywheelTuning(settings(), UNSET, rig);
        Result r = tuning.run();
        rig.typed = new Constants(Double.NaN, -1, Double.POSITIVE_INFINITY, 0);
        rig.patienceLoops = 100;
        assertTrue(String.join("\n", tuning.tuneByHand()).contains(r.pasteLines().get(1)));

        for (String fault : new String[]{"cancelled", "overspeed", "encoderStuck", "encoderReversed", "timeout", "lowBattery"}) {
            rig = wheel();
            tuning = new FlywheelTuning(settings(), UNSET, rig);
            tuning.run();
            rig.patienceLoops = Integer.MAX_VALUE;
            rig.fault = fault;
            rig.faultMs = rig.ms + (fault.equals("lowBattery") ? 0 : 8000);
            assertTrue(fault, String.join("\n", tuning.tuneByHand()).contains("STOPPED"));
            assertTrue(rig.event("byHandStopped"), rig.event("byHandStopped").endsWith("reason=" + fault));
            assertEquals(fault, "stop", rig.commands.get(rig.commands.size() - 1));
        }
    }

    @Test
    public void screenTellsThePersonWhatToDo() {
        List<String> seen = new ArrayList<>();
        FlywheelTuning[] tuning = new FlywheelTuning[1];
        SimRig rig = new SimRig(70, 1.0, 0.005, 12.8, 0.4, 1) {
            @Override public boolean accepted() {
                seen.clear();
                seen.addAll(tuning[0].screen());
                return super.accepted();
            }
        };
        rig.patienceLoops = 1500;
        tuning[0] = new FlywheelTuning(settings(), UNSET, rig);
        tuning[0].run();
        String screen = String.join("\n", seen);
        System.out.println(screen);
        assertTrue(screen, screen.contains("YOUR TURN") && screen.contains("average error") && screen.contains("Press A"));
    }

    @Test
    public void outputFollowsTheContractInEveryLocale() {
        Locale before = Locale.getDefault();
        try {
            Locale.setDefault(Locale.GERMANY);
            SimRig rig = wheel();
            Result r = run(rig, UNSET);
            assertEquals("PASS", r.outcome);
            assertEquals(1, rig.countEvents("final"));
            assertEquals(4, rig.countEvents("paste"));
            for (String e : rig.events) assertFalse(e, e.matches(".*\\d,\\d.*"));
            assertTrue(rig.event("final"), rig.event("final").contains(String.format(Locale.US, "kf=%.5f", r.proposed.kf)));
        } finally {
            Locale.setDefault(before);
        }
    }

    @Test
    public void sharedConfigIsNeverChanged() throws IllegalAccessException {
        List<Object> before = configValues();
        run(wheel(), UNSET);
        assertEquals(before, configValues());
    }

    private static List<Object> configValues() throws IllegalAccessException {
        List<Object> values = new ArrayList<>();
        for (Field f : ShooterConfig.class.getFields()) if (Modifier.isStatic(f.getModifiers())) values.add(f.get(null));
        return values;
    }

    // ---- Finding the RPS range ----

    /** Only the safe limit is given; the rest is found on the wheel. */
    private static FlywheelTuning.Settings automatic() {
        FlywheelTuning.Settings s = new FlywheelTuning.Settings();
        s.safeMaxRps = 58;
        return s;
    }

    @Test
    public void findsItsOwnRangeBelowTheSafeLimit() {
        int passed = 0, kfGood = 0;
        double fastest = 0;
        double[] seconds = new double[WHEELS];
        StringBuilder bad = new StringBuilder();
        for (int i = 0; i < WHEELS; i++) {
            SimRig rig = SimRig.random(i + 1);
            FlywheelTuning.Settings s = automatic();
            Result r = new FlywheelTuning(s, UNSET, rig).run();
            seconds[i] = rig.ms / 1000.0;
            for (double w : rig.trueRps) fastest = Math.max(fastest, w);
            if (!r.outcome.equals("PASS")) {
                bad.append(i + 1).append(':').append(r.reason).append(' ').append(rig.event("range")).append(rig.event("model")).append('\n');
                continue;
            }
            passed++;
            if (Math.abs(r.proposed.kf * rig.k - 1) < 0.01) kfGood++;
        }
        String report = String.format(Locale.US, "automatic range: passed %d, kf within 1%%: %d, fastest %.1f RPS, run s median %.0f max %.0f%n%s",
                passed, kfGood, fastest, percentile(seconds, 0.5), percentile(seconds, 1), bad);
        System.out.println(report);
        assertTrue(report, passed >= 95 && kfGood >= 95 && fastest < 58);
    }

    @Test
    public void weakMotorLimitsTheRangeInsteadOfTheSafeLimit() {
        SimRig rig = new SimRig(45, 1, 0.005, 12.5, 0.4, 1);
        FlywheelTuning.Settings s = automatic();
        Result r = new FlywheelTuning(s, UNSET, rig).run();
        double at80 = 45 * (0.8 * (12.5 - 0.4 * 0.8) / 12 - 0.005);
        System.out.println(rig.event("range"));
        assertEquals("PASS", r.outcome);
        assertEquals(at80, s.maxTuneRps, 1);
        assertEquals(at80, r.usableRps, 1);
    }

    @Test
    public void stiffWheelShowsUpInKs() {
        SimRig rig = new SimRig(75, 1, 0.03, 12.8, 0.4, 1);
        Result r = new FlywheelTuning(automatic(), UNSET, rig).run();
        assertEquals(r.reason, "PASS", r.outcome);
        assertEquals(0.03, r.proposed.ks, 0.004);
        assertEquals(1 / 75.0, r.proposed.kf, 0.01 / 75);
    }

    @Test
    public void typedNumbersAreKept() {
        FlywheelTuning.Settings s = automatic();
        s.mainRps = 42;
        assertEquals("PASS", new FlywheelTuning(s, UNSET, wheel()).run().outcome);
        assertEquals(42, s.mainRps, 0);
        assertTrue(s.minRps > 0 && s.minRps < 42 && s.maxTuneRps > 42);
    }

    // ---- Story 2: safety ----

    @Test
    public void everyFaultStopsTheMotorAtOnce() {
        faultsStopTheMotor(false);
        faultsStopTheMotor(true);
    }

    private static void faultsStopTheMotor(boolean automatic) {
        SimRig healthy = wheel();
        new FlywheelTuning(automatic ? automatic() : settings(), UNSET, healthy).run();
        for (String fault : new String[]{"cancelled", "overspeed", "encoderStuck", "encoderReversed", "timeout", "lowBattery"}) {
            for (double when : new double[]{0.05, 0.1, 0.3, 0.5, 0.7, 0.9}) { // different steps of the run
                SimRig rig = wheel();
                rig.fault = fault;
                rig.faultMs = (long) (healthy.ms * when);
                Result r = new FlywheelTuning(automatic ? automatic() : settings(), UNSET, rig).run();
                String where = fault + " at " + when + " -> " + r.reason;
                assertEquals(where, "FAIL", r.outcome);
                assertEquals(where, fault, r.reason);
                assertEquals(where, "stop", rig.commands.get(rig.commands.size() - 1));
                assertEquals(where, 0, rig.lastPower(), 0);
                assertNoConstants(rig);
                if (fault.equals("cancelled") || fault.equals("overspeed")) {
                    assertTrue(where, rig.ms - rig.faultMs <= rig.loopMs);
                }
                if (fault.startsWith("encoder")) { // seen as soon as the wheel is next powered: never runs away
                    assertTrue(where + " reached " + rig.w, rig.w < settings().safeMaxRps);
                }
            }
        }
    }

    private static void assertNoConstants(SimRig rig) {
        assertEquals(1, rig.countEvents("final"));
        assertEquals(0, rig.countEvents("paste"));
        assertFalse(rig.event("final"), rig.event("final").matches(".* (kf|kp|kA)=.*"));
    }

    @Test
    public void badSettingsNeverSpinTheWheelAndAreNamed() {
        SimRig rig = wheel();
        FlywheelTuning.Settings s = settings();
        s.mainRps = 50; // above the highest
        s.safeMaxRps = 0;
        FlywheelTuning tuning = new FlywheelTuning(s, UNSET, rig);
        assertEquals("settings", tuning.run().reason);
        assertEquals(0, rig.maxPower, 0);
        String screen = String.join("\n", tuning.screen());
        assertTrue(screen, screen.contains("SAFE_MAX_RPS must be set"));
        s.safeMaxRps = 60;
        assertEquals("MAIN_RPS must be below MAX_TUNE_RPS", s.problem());
        s = automatic();
        s.mainRps = 52; // 58 / 1.15 = 50.4
        assertTrue(s.problem(), s.problem().contains("MAIN_RPS must be below 50.4"));

        s = settings();
        s.safeMaxRps = 40;
        assertNotNull(s.problem());
        assertNull(settings().problem());
    }

    // ---- Story 3: moving target ----

    @Test
    public void kaIsKeptOnlyWhenItHelps() {
        int kept = 0, wrong = 0;
        for (int i = 1; i <= 20; i++) {
            if (run(SimRig.random(i), UNSET).proposed.kA > 0) kept++;
            SimRig dead = SimRig.random(i);
            dead.ignoreKa = true; // kA does nothing on this wheel
            if (run(dead, UNSET).proposed.kA > 0) wrong++;
        }
        System.out.println("kA kept " + kept + "/20, kept when useless " + wrong + "/20");
        assertTrue("kept " + kept, kept >= 15);
        assertTrue("wrong " + wrong, wrong <= 3); // 5% test
    }

    @Test
    public void trackingLimitMatchesTheTrueWheel() {
        // Slow and weak: runs out of motor power going up.
        SimRig rig = new SimRig(60, 2.5, 0.005, 12.4, 0.4, 5);
        Result r = run(rig, UNSET);
        double u = rig.batteryV - rig.sagV;
        double top = 35 + Math.min(r.trackUpRpsPerS * 1.5, 18) / 2; // highest RPS of that ramp
        double physical = (rig.k * (u / 12 - rig.friction) - top) / rig.tau;
        System.out.println("track " + rig.event("tracking") + " physical up " + physical);
        assertEquals("power", r.trackUpLimitedBy);
        assertTrue(r.trackUpRpsPerS + " vs " + physical, r.trackUpRpsPerS > 0 && r.trackUpRpsPerS <= physical);
        assertFalse(rig.event("tracking").contains("Mps"));
        assertTrue(trueRampError(rig, r.proposed, r.trackUpRpsPerS) <= 0.5 + 0.2);
        assertTrue(trueRampError(rig, r.proposed, r.trackUpRpsPerS * 1.25 * 1.25 * 1.25) > 0.5);
    }

    /** Worst true error while ramping up over the same span the tuner used. */
    private static double trueRampError(SimRig like, Constants c, double rate) {
        SimRig rig = new SimRig(like.k, like.tau, like.friction, like.batteryV, like.sagV, 77);
        double span = Math.min(rate * 1.5, 24), low = Math.min(35 - span / 2, 44 - span);
        rig.w = low;
        rig.ms = like.ms; // same battery drain
        double worst = 0;
        for (int i = 0; i < 100 + (int) ((span / rate + 0.3) * 50); i++) {
            double target = Math.min(low + span, low + rate * Math.max(0, i - 100) * 0.02);
            rig.drive(target, c);
            rig.endLoop();
            if (i > 100) worst = Math.max(worst, Math.abs(rig.w - target));
        }
        return worst;
    }

    @Test
    public void drivingSpeedNeedsATableSlope() {
        FlywheelTuning.Settings s = settings();
        s.tableSlopeRpsPerM = 5;
        SimRig rig = wheel();
        Result r = new FlywheelTuning(s, UNSET, rig).run();
        assertTrue(rig.event("tracking"), rig.event("tracking").contains(String.format(Locale.US, "upMps=%.2f", r.trackUpRpsPerS / 5)));
    }

    // ---- Story 4: spin-up ----

    @Test
    public void spinUpLimitMatchesFullPower() {
        for (int i = 1; i <= 10; i++) {
            SimRig rig = SimRig.random(i);
            Result r = run(rig, UNSET);
            SimRig full = SimRig.random(i);
            full.motorPower = 1;
            full.ms = rig.ms; // same battery drain
            long start = full.ms;
            while (full.w < 35 - 0.5) full.step();
            double fastest = full.ms - start;
            assertEquals("wheel " + i, 1, r.spinUpLimitMs / fastest, 0.05);
            assertTrue(r.spinUpMs + " vs " + fastest, r.spinUpMs > fastest * 0.95);
        }
    }

    @Test
    public void slowControllerSuggestsACutoff() {
        // A rig that never gives more than 60% power on spin-up: the gap must show.
        SimRig rig = new SimRig(75, 0.8, 0.005, 12.8, 0.4, 1) {
            @Override public void drive(double target, Constants c) {
                super.drive(target, c);
                if (w < 30) nextPower = Math.min(nextPower, 0.5);
            }
        };
        FlywheelTuning tuning = new FlywheelTuning(settings(), UNSET, rig);
        Result r = tuning.run();
        assertTrue(rig.event("spinup"), r.spinUpGapMs > 500 && rig.event("spinup").endsWith("cutoffSuggested=true"));
    }

    // ---- What people read ----

    @Test
    public void screenIsPlainWords() {
        SimRig rig = wheel();
        FlywheelTuning tuning = new FlywheelTuning(settings(), UNSET, rig);
        Result r = tuning.run();
        List<String> screen = tuning.screen();
        System.out.println(String.join("\n", screen));
        assertTrue(screen.containsAll(r.pasteLines()) && r.pasteLines().size() == 4);
        for (String line : screen) assertFalse(line, line.contains("event=") || line.contains("NaN"));

        for (String reason : new String[]{"cancelled", "settings", "lowBattery", "overspeed", "encoderStuck", "encoderReversed",
                "timeout", "tooWeak", "sensorNoise", "poorFit", "outOfTolerance", "oscillating"}) {
            assertFalse(reason, FlywheelTuning.explain(reason).equals(FlywheelTuning.explain("unknown")));
        }
    }
}
