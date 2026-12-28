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
import java.util.Collections;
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
        double coldFriction = 0, warmS = 5; // extra 12 V power at first; fades as the wheel runs
        double turningS = 0;
        double stiction = 0; // 12 V power that gets a resting wheel moving

        final List<String> commands = new ArrayList<>(), events = new ArrayList<>();
        final List<Double> trueRps = new ArrayList<>(); // one per ms
        double maxPower = 0;

        int motor2 = 1; // 1 = helps, 0 = no power cable, -1 = backwards
        private int alone = 0; // the only powered motor, 0 = both
        boolean bothPowered = false; // ever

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
            double u = (alone == 2 ? motor2 : 1) * motorPower * trueVolts() / 12;
            if (u < 0 && w == 0) revs += 10 * u * 0.001; // slowly backwards: enough for the encoder to show it
            double rub = friction + coldFriction * Math.exp(-turningS / warmS);
            if (w > 0) turningS += 0.001;
            double drive = k * (u - (w > 0 ? rub : Math.min(rub, u)) - squareFriction * w * w);
            if (w > 0 || u >= stiction) w = Math.max(0, w + 0.001 / tau * (drive - w));
            revs += w * 0.001;
            ms++;
            trueRps.add(w);
            if (ms % HUB_MS == 0) {
                double now = counts();
                hub = (now - countsAtHub) / CPR / (HUB_MS / 1000.0);
                countsAtHub = now;
            }
        }

        /** The loop's clock against the moment the hub counted: 1.2 to 1.5 ms rms in the robot's logs of 2026-12-23. */
        double clockJitterMs = 1.3;
        private final Random clock = new Random(5);
        private long jitterAtMs = -1, jitterNs;

        @Override public long nowNs() {
            if (jitterAtMs != ms) {
                jitterAtMs = ms;
                jitterNs = (long) (1e6 * clockJitterMs * Math.max(-3, Math.min(3, clock.nextGaussian())));
            }
            return ms * 1_000_000L + 10_000_000 + jitterNs; // starts at 10 ms, so it is never negative
        }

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
            wanted = searched ? start : new Constants(start.ks, start.kV, kpShare * suggestedKp, start.kA);
        }

        boolean search = false, searched = false; // press Y once

        @Override public boolean autoKpPressed() {
            boolean press = search && !searched;
            searched |= press;
            return press;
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
            alone = 0;
            kpUsed.add(c.kp);
            double r = rate.update(nowNs(), target);
            nextPower = KMotor.shapePower((target > 0 ? c.ks : 0) + c.kV * target + c.kp * (target - hubRps()) + (ignoreKa ? 0 : c.kA * r), volts());
        }

        @Override public void openLoop(double power) {
            commands.add("openLoop");
            alone = 0;
            nextPower = KMotor.shapePower(power, volts());
        }

        @Override public void openLoopOne(int motor, double power) {
            openLoop(power);
            alone = motor;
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
            bothPowered |= commanded > 0 && alone == 0;
            for (int i = 0; i < loopMs && !faulty("timeout"); i++) step();
            if (faulty("timeout")) ms += 60_000; // the loop hung
            motorPower = commanded; // acts one loop late
            sensedVolts = Math.round((trueVolts() + 0.02 * random.nextGaussian()) * 100) / 100.0;
        }

        @Override public void log(String event) { events.add(event); }

        @Override public void row(String csv) { }

        /** Steady 12 V power per RPS, all friction included: what kV should be when ks is 0. */
        public double trueKv(double rps) {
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
        int suggested = 0, ksGood = 0, kvGood = 0, kaGood = 0, passed = 0;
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
            if (Math.abs(r.model.kV * rig.k - 1) < 0.01) kvGood++;
            if (Math.abs(r.model.kA / (rig.tau / rig.k) - 1) < 0.05) kaGood++;
            excess[i] = excessError(i + 1, r.proposed);
            gap[i] = r.spinUpGapMs;
            if (r.cutoffSuggested()) suggested++;
        }
        String report = String.format(Locale.US, "passed %d, ks within 0.004: %d, kV within 1%%: %d, kA within 5%%: %d, suggested kP error above best: median %.1f%% p90 %.1f%%, "
                        + "gap ms median %.0f p90 %.0f, run s median %.0f max %.0f%n%s", passed, ksGood, kvGood, kaGood, 100 * percentile(excess, 0.5),
                100 * percentile(excess, 0.9), percentile(gap, 0.5), percentile(gap, 0.9), percentile(seconds, 0.5), percentile(seconds, 1), bad);
        System.out.println(report + "cutoff suggested " + suggested);
        assertTrue("a cutoff does not help these wheels, suggested on " + suggested, suggested <= 5);
        assertTrue(report, passed >= 95 && ksGood >= 95 && kvGood >= 95 && kaGood >= 95);
        assertTrue(report, percentile(excess, 0.5) <= 0.05 && percentile(excess, 0.9) <= 0.12);
    }

    /** How much worse the chosen kP's true RMS error is than the best kP of a dense sweep, on the same steps. */
    private static double excessError(long wheel, Constants c) {
        double best = Double.POSITIVE_INFINITY;
        for (double m = 0.25; m <= 4; m *= 1.15) {
            best = Math.min(best, trueStepError(wheel, new Constants(c.ks, c.kV, c.kp * m, 0)));
        }
        return trueStepError(wheel, new Constants(c.ks, c.kV, c.kp, 0)) / best - 1;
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

        assertEquals("out of tolerance", "PASS", run(wheel(), new Constants(tuned.ks, tuned.kV * 1.3, tuned.kp, 0)).outcome);
        assertEquals("slow to respond", "PASS", run(wheel(), new Constants(tuned.ks, tuned.kV, tuned.kp * 0.15, 0)).outcome);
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
    public void oneButtonFindsAGoodKpOnManyWheels() {
        double[] excess = new double[WHEELS], share = new double[WHEELS];
        for (int i = 0; i < WHEELS; i++) {
            SimRig rig = SimRig.random(i + 1);
            rig.search = true;
            Result r = run(rig, UNSET);
            assertEquals("wheel " + (i + 1) + " " + r.reason, "PASS", r.outcome);
            assertEquals("A right after the search takes what it found", 1, rig.countEvents("autoKp"));
            double[] ks = rig.kpUsed.stream().mapToDouble(x -> x).toArray();
            assertTrue("a higher kP was tried", java.util.Arrays.stream(ks).max().getAsDouble() >= 1.2 * r.proposed.kp);
            share[i] = r.proposed.kp / r.model.highestKp();
            assertTrue("kPs tried", rig.kpUsed.stream().distinct().count() >= 4);
            excess[i] = excessError(i + 1, r.proposed);
        }
        java.util.Arrays.sort(excess);
        java.util.Arrays.sort(share);
        System.out.println(String.format("automatic kP / highestKp: min %.2f median %.2f max %.2f", share[0], share[WHEELS / 2], share[WHEELS - 1]));
        System.out.println(String.format("automatic kP error above best: median %.1f%% p90 %.1f%% max %.1f%%",
                100 * excess[WHEELS / 2], 100 * excess[WHEELS * 9 / 10], 100 * excess[WHEELS - 1]));
        assertTrue(excess[WHEELS / 2] < 0.02 && excess[WHEELS * 9 / 10] < 0.05);
    }

    @Test
    public void afterTheSearchThePersonCanStillChangeKp() {
        double[] found = new double[1];
        SimRig rig = new SimRig(75, 1, 0.005, 12.8, 0.4, 1) {
            @Override public void startByHand(Constants start, double suggestedKp) {
                super.startByHand(start, suggestedKp);
                if (!searched) return;
                found[0] = start.kp;
                typed = new Constants(start.ks, start.kV, 0.8 * start.kp, start.kA);
            }
        };
        rig.search = true;
        Result r = run(rig, UNSET);
        assertEquals("PASS", r.outcome);
        assertEquals(0.8 * found[0], r.proposed.kp, 1e-9);
    }

    @Test
    public void searchTakesTheHighestKpThatIsNotClearlyWorse() {
        double[] low = {2.0, 2.1, 2.05, 2.02}, best = {1.0, 1.02, 0.99, 1.01}, same = {1.01, 0.99, 1.03, 1.0}, worse = {1.3, 1.35, 1.28, 1.32};
        assertEquals(2, FlywheelTuning.pickKp(new double[][]{low, best, same, worse}, 4));
        assertEquals("one that swings, and those above it, do not count", 1, FlywheelTuning.pickKp(new double[][]{low, best, same, worse}, 2));
        double[] noisy = {1.0, 1.3, 0.95, 1.1}; // 9% worse on average, but too noisy to be called clearly worse
        assertEquals("a higher kP may not cost accuracy", 1, FlywheelTuning.pickKp(new double[][]{low, best, noisy}, 3));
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

    /** The real run of 2026-12-23: at kP 1.8 the screen said "steady" while the motor went on and off. */
    @Test
    public void slammingKpIsAWarningAndCanBeAccepted() {
        List<String> seen = new ArrayList<>();
        FlywheelTuning[] tuning = new FlywheelTuning[1];
        // A heavy wheel that does not swing, read by a hub that jumps a step either way, like the real one.
        SimRig rig = new SimRig(70, 2.5, 0.005, 12.8, 0.4, 1) {
            @Override public double hubRps() { return super.hubRps() + (handFromMs == 0 ? 0 : ms / HUB_MS % 2 == 0 ? 1 / 1.4 : -1 / 1.4); }

            @Override public boolean accepted() {
                seen.clear();
                seen.addAll(tuning[0].screen());
                return ms - handFromMs > 15_000; // A held down, after a few scored cycles
            }
        };
        rig.typed = new Constants(0.005, 1 / 70.0, 1.0, 0);
        FlywheelTuning.Settings s = settings();
        s.byHandTimeoutS = 30;
        tuning[0] = new FlywheelTuning(s, UNSET, rig);
        tuning[0].run();
        assertNotNull(rig.event("byHand"));
        String trial = null;
        for (String e : rig.events) if (e.contains("label=byHand")) trial = e;
        assertNotNull(trial);
        assertTrue(trial, trial.contains("slamming=true") && trial.contains("oscillating=false"));
        String screen = String.join("\n", seen);
        assertTrue(screen, screen.contains("The motor is SLAMMING on and off"));
        assertTrue(screen, screen.contains("motor SLAMMING on and off"));
        assertFalse(screen, screen.contains("steady"));
    }

    @Test
    public void aNewKpIsNotAcceptedBeforeItsScore() {
        SimRig rig = wheel();
        rig.patienceLoops = 0; // A held down from the start
        run(rig, UNSET);
        int trial = -1, accepted = -1;
        for (int i = 0; i < rig.events.size() && accepted < 0; i++) {
            if (rig.events.get(i).startsWith("event=trial phase=KP")) trial = i;
            if (rig.events.get(i).startsWith("event=byHand ")) accepted = i;
        }
        assertTrue(trial + " " + accepted, trial >= 0 && accepted > trial);
    }

    @Test
    public void suggestedKpIsNeverCalledSlamming() {
        double most = 0;
        for (int i = 1; i <= WHEELS; i++) {
            SimRig rig = SimRig.random(i);
            rig.patienceLoops = 500; // several scored cycles of steps
            FlywheelTuning tuning = new FlywheelTuning(settings(), UNSET, rig);
            tuning.run();
            rig.patienceLoops = 1000; // by hand: steps and ramps
            tuning.tuneByHand();
            rig.patienceLoops = 1000; // driving: a target that ramps, then jumps
            rig.driving = t -> t < 10 ? 35 + 8 * Math.sin(t) : (int) (t / 2) % 2 == 0 ? 25 : 42;
            tuning.tuneByHand();
            for (String e : rig.events) {
                if (!e.startsWith("event=trial ") || !e.contains("label=byHand")) continue;
                assertTrue("wheel " + i + " " + e, e.contains("slamming=false"));
                most = Math.max(most, Double.parseDouble(e.replaceAll(".*powerJump=([0-9.]+).*", "$1")));
            }
        }
        System.out.println("highest powerJump at the suggested kP " + most);
    }

    @Test
    public void wheelStopsWhenNobodyAcceptsAKp() {
        SimRig rig = wheel();
        rig.patienceLoops = Integer.MAX_VALUE;
        assertEquals("timeout", run(rig, UNSET).reason);
        assertEquals("stop", rig.commands.get(rig.commands.size() - 1));
        assertTrue(rig.ms < 760_000);
    }

    @Test
    public void afterTheRunAllFourCanBeSetByHand() {
        SimRig rig = wheel();
        FlywheelTuning tuning = new FlywheelTuning(settings(), UNSET, rig);
        assertFalse("nothing measured yet", tuning.canTuneByHand());
        Result r = tuning.run();
        Constants p = r.proposed;
        rig.typed = new Constants(p.ks + 0.001, p.kV * 1.01, p.kp * 0.9, p.kA * 0.5);
        rig.patienceLoops = 1500;
        String screen = String.join("\n", tuning.tuneByHand());
        assertTrue(screen, screen.contains(String.format(Locale.US, "kV = %.6f;", rig.typed.kV))
                && screen.contains(String.format(Locale.US, "kA = %.6f;", rig.typed.kA)));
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
    public void zeroKpIsNotAccepted() {
        SimRig rig = wheel();
        rig.kpShare = 0;
        rig.patienceLoops = 100; // A pressed every loop from then on
        FlywheelTuning.Settings s = settings();
        s.byHandTimeoutS = 15;
        FlywheelTuning.Result r = new FlywheelTuning(s, UNSET, rig).run();
        assertEquals("timeout", r.reason);
        assertTrue(rig.events.stream().noneMatch(e -> e.startsWith("event=byHand ")));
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

    /** The first real runs (2026-12-23) stopped at 13% and 17% power, wheel still held by friction, as "encoderStuck". */
    @Test
    public void wheelThatNeedsAPushToStartIsMeasured() {
        for (double stiction : new double[]{0.1, 0.17, 0.25, 0.33}) {
            for (int seed = 0; seed < 5; seed++) {
                SimRig rig = SimRig.random(seed);
                rig.stiction = stiction;
                FlywheelTuning.Settings s = new FlywheelTuning.Settings();
                s.safeMaxRps = 58;
                Result r = new FlywheelTuning(s, UNSET, rig).run();
                String who = "stiction " + stiction + " seed " + seed + " " + r.reason;
                assertEquals(who, "PASS", r.outcome);
                assertEquals(who, 1 / rig.k, r.proposed.kV, 0.02 / rig.k);
                assertEquals(who, rig.friction, r.proposed.ks, 0.006);
            }
        }
    }

    /** The wheel of 2026-12-23: a lot of friction, more of it cold and at rest. Mixed cold and warm data failed as "poorFit". */
    @Test
    public void coldWheelWithALotOfFrictionPasses() {
        for (int seed = 0; seed < 5; seed++) {
            SimRig rig = new SimRig(73, 1.25, 0.19, 12.6, 0.6, seed);
            rig.coldFriction = 0.06;
            rig.stiction = 0.27;
            FlywheelTuning.Settings s = new FlywheelTuning.Settings();
            s.safeMaxRps = 58;
            Result r = new FlywheelTuning(s, UNSET, rig).run();
            System.out.println("cold wheel " + rig.event("model") + rig.event("modelCheck") + " run s " + rig.ms / 1000);
            assertEquals(r.reason, "PASS", r.outcome);
            assertEquals(0.19, r.proposed.ks, 0.01);
            assertEquals(1 / 73.0, r.proposed.kV, 0.0003);
        }
    }

    /** Steps 3 to 5 on the wheel of 2026-12-23, against the constants ShooterConfig has now, at the kPs a person would pick. */
    @Test
    public void highFrictionWheelBeatsTheOldConstants() {
        for (double kp : new double[]{0.1, 0.12, 0.15, 0.2}) {
            for (int seed = 0; seed < 3; seed++) {
                SimRig rig = new SimRig(73, 1.27, 0.175, 12.6, 0.9, seed);
                rig.stiction = 0.25;
                rig.kpShare = kp / 0.109;
                FlywheelTuning.Settings s = new FlywheelTuning.Settings();
                s.safeMaxRps = 58;
                Result r = new FlywheelTuning(s, new Constants(0, 0.0158, 0.1425, 0), rig).run();
                System.out.println("old vs new kp " + kp + " " + rig.event("spinup") + " " + rig.event("compare") + " " + rig.event("final"));
                assertEquals(kp + " " + r.reason, "PASS", r.outcome);
                if (kp < 0.2) assertTrue(r.proposed.kA > 0); // at 0.2 kA helps too little to be sure
                assertTrue(r.newRms < r.currentRms);
            }
        }
    }

    /** The real wheel's friction was still falling a minute into the run: the ramps alone measured it too high. */
    @Test
    public void slowlyWarmingWheelIsMeasuredWarm() {
        for (int seed = 0; seed < 5; seed++) {
            SimRig rig = new SimRig(73, 1.25, 0.15, 12.6, 0.6, seed);
            rig.coldFriction = 0.06;
            rig.warmS = 30;
            rig.stiction = 0.23;
            FlywheelTuning.Settings s = new FlywheelTuning.Settings();
            s.safeMaxRps = 58;
            Result r = new FlywheelTuning(s, UNSET, rig).run();
            assertEquals(r.reason, "PASS", r.outcome);
            for (double rps : new double[]{15, 48}) {
                double warm = 0.15 + rps / 73;
                double error = (r.model.ks + r.model.kV * rps) / warm - 1;
                System.out.println("warming wheel seed " + seed + " at " + rps + " RPS: " + 100 * error + "%");
                assertEquals("power at " + rps + " RPS", 0, error, 0.015);
            }
        }
    }

    /** Friction that changes between the two passes must show, and a wheel that stays the same must not look like it. */
    @Test
    public void passesThatDisagreeAreReported() {
        for (boolean changes : new boolean[]{false, true}) {
            SimRig rig = new SimRig(73, 1.25, 0.15, 12.6, 0.6, 3) {
                @Override void step() {
                    if (changes && event("pass") != null) coldFriction = 0.06; // starts to rub
                    super.step();
                }
            };
            rig.warmS = 1e9;
            FlywheelTuning.Settings s = new FlywheelTuning.Settings();
            s.safeMaxRps = 58;
            Result r = new FlywheelTuning(s, UNSET, rig).run();
            assertEquals(2, rig.countEvents("pass"));
            System.out.println("repeat changes=" + changes + " " + r.model.repeatPct);
            assertEquals(changes, r.model.repeatPct > s.fitWarnPct);
        }
    }

    /** Pressing Stop makes the hub answer 0 in the middle of a loop, before anything else shows it. */
    @Test
    public void stopIsNotReportedAsABrokenEncoder() {
        SimRig rig = new SimRig(70, 1.0, 0.005, 12.8, 0.4, 1) {
            boolean stopped = false;
            @Override public int counts() {
                stopped |= ms > 30_000;
                return stopped ? 0 : super.counts();
            }
            @Override public boolean cancelled() { return stopped; }
        };
        assertEquals("cancelled", run(rig, UNSET).reason);
    }

    /** A backwards second motor must be found before both are ever powered together: they would stall each other. */
    @Test
    public void badSecondMotorIsFoundBeforeBothRun() {
        for (int seed = 0; seed < 20; seed++) {
            for (int motor2 : new int[]{0, -1}) {
                SimRig rig = SimRig.random(seed);
                rig.motor2 = motor2;
                FlywheelTuning tuning = new FlywheelTuning(settings(), UNSET, rig);
                assertEquals(motor2 == 0 ? "motor2Stuck" : "motor2Reversed", tuning.run().reason);
                assertFalse("both ran", rig.bothPowered);
                assertEquals(0, rig.lastPower(), 0);
                assertTrue(String.join("\n", tuning.screen()).contains("otor 2"));
            }
        }
    }

    @Test
    public void unpluggedEncoderIsCaughtBeforeTheWheelIsFast() {
        for (double safeMax : new double[]{30, 58}) {
            for (int seed = 0; seed < 5; seed++) {
                SimRig rig = SimRig.random(seed);
                rig.fault = "encoderStuck";
                rig.faultMs = 0;
                FlywheelTuning.Settings s = new FlywheelTuning.Settings();
                s.safeMaxRps = safeMax;
                assertEquals("encoderStuck", new FlywheelTuning(s, UNSET, rig).run().reason);
                double top = Collections.max(rig.trueRps);
                assertTrue("reached " + top + " with limit " + safeMax, top < safeMax);
                assertEquals(0, rig.lastPower(), 0);
            }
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
        assertTrue(screen, screen.contains("YOUR TURN") && screen.contains("in jumps") && screen.contains("driving") && screen.contains("Press A"));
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
            assertTrue(rig.event("final"), rig.event("final").contains(String.format(Locale.US, "kV=%.6f", r.proposed.kV)));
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
        int passed = 0, kvGood = 0;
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
            if (Math.abs(r.proposed.kV * rig.k - 1) < 0.01) kvGood++;
        }
        String report = String.format(Locale.US, "automatic range: passed %d, kV within 1%%: %d, fastest %.1f RPS, run s median %.0f max %.0f%n%s",
                passed, kvGood, fastest, percentile(seconds, 0.5), percentile(seconds, 1), bad);
        System.out.println(report);
        assertTrue(report, passed >= 95 && kvGood >= 95 && fastest < 58);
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
        assertEquals(1 / 75.0, r.proposed.kV, 0.01 / 75);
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
        assertFalse(rig.event("final"), rig.event("final").matches(".* (kV|kp|kA)=.*"));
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
        int stoppedEarly = 0; // noise ends about 3% of runs early, on a slower ramp than the motor could do (600 runs)
        for (int seed = 0; seed < 10; seed++) {
            // Slow and weak: runs out of motor power going up.
            SimRig rig = new SimRig(60, 2.5, 0.005, 12.4, 0.4, seed);
            Result r = run(rig, UNSET);
            double u = rig.batteryV - rig.sagV;
            double top = 35 + Math.min(r.trackUpRpsPerS * 1.5, 18) / 2; // highest RPS of that ramp
            double physical = (rig.k * (u / 12 - rig.friction) - top) / rig.tau;
            // A ramp may outrun the motor near its top and still end inside the tolerance: up to one step of the search.
            assertTrue(r.trackUpRpsPerS + " vs " + physical, r.trackUpRpsPerS > 0 && r.trackUpRpsPerS <= 1.3 * physical);
            assertFalse(rig.event("tracking").contains("Mps"));
            assertTrue(trueRampError(rig, r.proposed, r.trackUpRpsPerS) <= 0.5 + 0.2);
            if (r.trackUpRpsPerS < 0.8 * physical) {
                stoppedEarly++;
                continue;
            }
            assertEquals("power", r.trackUpLimitedBy);
            assertTrue(trueRampError(rig, r.proposed, r.trackUpRpsPerS * 1.25 * 1.25 * 1.25) > 0.5);
        }
        assertTrue("stopped early " + stoppedEarly, stoppedEarly <= 2);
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
                "timeout", "motor2Reversed", "motor2Stuck", "tooWeak", "sensorNoise", "poorFit", "outOfTolerance", "oscillating"}) {
            assertFalse(reason, FlywheelTuning.explain(reason).equals(FlywheelTuning.explain("unknown")));
        }
    }

    @Test
    public void drivingTargetMovesALittleEachLoop() {
        FlywheelTuning.Profile p = new FlywheelTuning.Profile(32).hold(0.3).drive(35, 8);
        double most = 0;
        for (double t = 0.02; t < p.end() + 0.1; t += 0.02) {
            double step = p.at(t) - p.at(t - 0.02);
            assertTrue("never backwards", step >= -1e-9);
            most = Math.max(most, step);
        }
        assertEquals("fastest at the asked rate", 8 * 0.02, most, 0.002);
        assertEquals(35, p.at(p.end()), 1e-9);
    }

    @Test
    public void parabolaBottomIsFound() {
        List<double[]> points = new ArrayList<>();
        for (double x = 0; x <= 1; x += 0.25) points.add(new double[]{x, 0.2 + 3 * (x - 0.6) * (x - 0.6)});
        assertEquals(0.6, FlywheelTuning.parabola(points)[0], 1e-9);
        for (double[] p : points) p[1] = 1 - p[0]; // no bottom: the lowest point
        points.get(4)[1] = -1;
        assertEquals(1, FlywheelTuning.parabola(points)[0], 1e-9);
    }

    @Test
    public void fittedKaFollowsADrivingTargetBetterThanNoneOrAll() {
        double[] none = new double[20], fitted = new double[20], all = new double[20];
        for (int i = 0; i < 20; i++) {
            SimRig rig = SimRig.random(i + 1);
            rig.search = true;
            FlywheelTuning.Settings s = settings();
            s.tableSlopeRpsPerM = 8.3;
            Result r = new FlywheelTuning(s, UNSET, rig).run();
            assertEquals("wheel " + (i + 1) + " " + r.reason, "PASS", r.outcome);
            Constants c = r.proposed;
            none[i] = trueDrivingError(i + 1, new Constants(c.ks, c.kV, c.kp, 0));
            fitted[i] = trueDrivingError(i + 1, c);
            all[i] = trueDrivingError(i + 1, new Constants(c.ks, c.kV, c.kp, r.model.kA));
        }
        for (double[] a : new double[][]{none, fitted, all}) java.util.Arrays.sort(a);
        System.out.println(String.format("driving error: no kA %.2f, fitted %.2f, all of the measured kA %.2f RPS", none[10], fitted[10], all[10]));
        // 0.66 on average with a spread of 0.05 over 60 noise seeds. 0.6 only passed on a lucky one.
        assertTrue(fitted[10] < 0.8 * none[10] && fitted[10] < 0.8 * all[10]);
        assertTrue("worst wheel within tolerance", fitted[19] < 0.5);
    }

    /** True rms error on this wheel while the target slides up, down and back, at no more than 6 RPS per second. */
    private static double trueDrivingError(long wheel, Constants c) {
        FlywheelTuning.Profile p = new FlywheelTuning.Profile(35).drive(39, 6).drive(31, 6).drive(35, 6);
        double sum = 0;
        int runs = 12; // one run moves by 15% with where the encoder steps fall
        for (int run = 0; run < runs; run++) {
            SimRig rig = SimRig.random(wheel);
            rig.w = 35;
            rig.revs += 0.083 * run;
            for (int i = 0; i < 50; i++) {
                rig.drive(35, c);
                rig.endLoop();
            }
            int from = rig.trueRps.size();
            for (int i = 0; i * 0.02 < p.end(); i++) {
                rig.drive(p.at(i * 0.02), c);
                rig.endLoop();
                for (; from < rig.trueRps.size(); from++) sum += Math.pow(rig.trueRps.get(from) - p.at(i * 0.02), 2) / runs;
            }
        }
        return Math.sqrt(sum / (p.end() * 1000));
    }

    private static Result fineTune(SimRig rig, Constants current) {
        FlywheelTuning.Settings s = settings();
        s.fineTune = true;
        s.tableSlopeRpsPerM = 8.3;
        rig.kpShare = Double.NaN; // nobody sets kP: a by-hand step would fail
        return new FlywheelTuning(s, current, rig).run();
    }

    @Test
    public void fineTuningNeverMakesGoodConstantsWorse() {
        int kept = 0;
        double[] ratio = new double[30];
        for (int i = 0; i < 30; i++) {
            SimRig first = SimRig.random(i + 1);
            first.search = true;
            FlywheelTuning.Settings s = settings();
            s.tableSlopeRpsPerM = 8.3;
            Constants good = new FlywheelTuning(s, UNSET, first).run().proposed;
            SimRig rig = SimRig.random(i + 1);
            Result r = fineTune(rig, good);
            assertTrue("wheel " + (i + 1) + " " + r.reason, !r.outcome.equals("FAIL"));
            assertNull("no by-hand step", rig.event("byHand"));
            assertTrue("same wheel", r.currentMissPct < 3);
            assertTrue("the current kP is tried", rig.kpUsed.contains(good.kp));
            if (r.outcome.equals("KEEP_CURRENT")) kept++;
            Constants end = r.outcome.equals("PASS") ? r.proposed : good;
            ratio[i] = trueDrivingError(i + 1, end) * trueStepError(i + 1, end) / trueDrivingError(i + 1, good) / trueStepError(i + 1, good);
        }
        java.util.Arrays.sort(ratio);
        System.out.println(String.format("fine tuning good constants: kept %d of 30, true error x%.2f to x%.2f, median x%.2f", kept, Math.sqrt(ratio[0]), Math.sqrt(ratio[29]), Math.sqrt(ratio[15])));
        assertTrue(Math.sqrt(ratio[29]) < 1.1);
    }

    @Test
    public void fineTuningImprovesConstantsThatAreALittleOff() {
        int improved = 0; // noise hides the improvement in about 1 run of 25, which then says KEEP_CURRENT
        for (int seed = 1; seed <= 5; seed++) {
            SimRig rig = new SimRig(70, 1.0, 0.005, 12.8, 0.4, seed); // wheel() with other noise
            Constants off = new Constants(rig.friction, 1.01 / rig.k, 0.06, rig.tau / rig.k);
            Result r = fineTune(rig, off);
            assertFalse(r.reason, r.outcome.equals("FAIL"));
            if (!r.outcome.equals("PASS")) continue;
            improved++;
            assertTrue(r.newRms < r.currentRms);
            assertTrue(r.proposed.kp > off.kp);
        }
        assertTrue("improved " + improved + " of 5", improved >= 4);
    }

    @Test
    public void fineTuningSaysWhenTheWheelHasChanged() {
        SimRig rig = wheel();
        FlywheelTuning.Settings s = settings();
        s.fineTune = true;
        FlywheelTuning tuning = new FlywheelTuning(s, new Constants(0.05, 1.1 / rig.k, 0.1, 0.007), rig);
        Result r = tuning.run();
        assertTrue(r.currentMissPct > 3);
        assertEquals("only the new measurement counts", r.model.kV, r.proposed.kV, 1e-12);
        assertTrue(String.join(" ", tuning.screen()).contains("CHANGED"));
    }

    /** Built from the numbers the new robot's wheel measured on 2026-12-23, starting from the constants that run gave. */
    @Test
    public void fineTuningFindsKaOnAWheelLikeOurs() {
        int found = 0;
        for (int seed = 0; seed < 30; seed++) {
            SimRig rig = new SimRig(1 / 0.01246, 1.748, 0.176, 12.7, 0.4, seed);
            FlywheelTuning.Settings s = new FlywheelTuning.Settings();
            s.safeMaxRps = 58;
            s.fineTune = true;
            s.tableSlopeRpsPerM = 8.3;
            Result r = new FlywheelTuning(s, new Constants(0.17607, 0.01246, 0.28499, 0.02177), rig).run();
            assertTrue(r.reason, !r.outcome.equals("FAIL"));
            double share = r.proposed.kA / r.model.kA;
            if (Math.abs(share - r.model.drivingKa(r.proposed.kp) / r.model.kA) < 0.2) found++; // kP does the rest, so it depends on kP
        }
        System.out.println("wheel like ours: kA found " + found + "/30");
        assertTrue("found " + found, found >= 29);
    }

    @Test
    public void fineTuningNeedsConstants() {
        SimRig rig = wheel();
        assertEquals("settings", fineTune(rig, UNSET).reason);
        assertEquals("never powered", 0, rig.maxPower, 0);
    }

    // ---- Tuning with balls ----

    /** The robot's wheel of 2026-12-25 at FlywheelTuner's RPS, on a battery the intakes pull down. */
    private static SimRig loadedWheel() {
        return new SimRig(1 / 0.013431, 0.026551 / 0.013431, 0.196855, 12.8, 0.4, 1) {
            private boolean loaded = false;
            @Override public void load(boolean on) { loaded = on; }
            @Override double trueVolts() { return super.trueVolts() - (loaded && motorPower > 0 ? 0.6 : 0); }
            @Override void step() {
                if (loaded && motorPower > 0) loadedMs++;
                super.step();
            }
        };
    }

    private static long loadedMs;

    private static FlywheelTuning.Settings loadedSettings() {
        FlywheelTuning.Settings s = new FlywheelTuning.Settings();
        s.minRps = 47;
        s.mainRps = 51;
        s.maxTuneRps = 54;
        s.safeMaxRps = 58;
        s.tableSlopeRpsPerM = 6.8;
        s.autoKpTo = 3;
        s.autoKpValues = 5;
        return s;
    }

    @Test
    public void findsTheConstantsNearShootingSpeedOnALoadedBattery() {
        SimRig rig = loadedWheel();
        loadedMs = 0;
        rig.search = true;
        Result r = new FlywheelTuning(loadedSettings(), UNSET, rig).run();
        System.out.println("loaded: " + rig.event("final") + "\n" + rig.event("autoKp") + "\n" + rig.event("kA") + "\n" + rig.event("exponentPoint") + "\nseconds " + rig.ms / 1000 + ", loaded " + loadedMs / 1000 + " volts " + rig.volts());
        assertEquals(r.reason, "PASS", r.outcome);
        double needed = 0.196855 + 0.013431 * 60;
        assertEquals("power at 60 RPS, the fastest shot", needed, r.proposed.ks + r.proposed.kV * 60, 0.02 * needed);
        assertEquals("power held at main RPS", 0.196855 + 0.013431 * 51, r.holdPower * r.holdVolts / 12, 0.015);
    }

    @Test
    public void aJammedIntakeEndsTheRunWithTheMotorOff() {
        SimRig rig = new SimRig(70, 1.0, 0.005, 12.8, 0.4, 1) {
            @Override public String loadProblem() { return ms > 8000 ? "stalled" : null; }
        };
        Result r = run(rig, UNSET);
        assertEquals("intakeJam", r.reason);
        assertEquals("stop", rig.commands.get(rig.commands.size() - 1));
    }
}
