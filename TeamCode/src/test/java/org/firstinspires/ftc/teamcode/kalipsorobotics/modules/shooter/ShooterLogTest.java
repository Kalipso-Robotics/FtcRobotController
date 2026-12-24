package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter.FlywheelTuning;
import org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter.FlywheelTuningTest.SimRig;
import org.junit.After;
import org.junit.Test;

import java.io.IOException;
import java.io.StringWriter;
import java.io.Writer;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.IntToDoubleFunction;

public class ShooterLogTest {
    private static final double STEP = 1 / 1.4; // one hub velocity step

    @After
    public void logOff() {
        ShooterConfig.SHOT_LOG = false;
    }

    /** Feeds the detector what the hub would report: a new value every 50 ms, read every 20 ms. */
    private static List<ShooterLog.Dip> detect(IntToDoubleFunction target, IntToDoubleFunction rps, int endMs) {
        ShooterLog.DipDetector d = new ShooterLog.DipDetector();
        List<ShooterLog.Dip> dips = new ArrayList<>();
        double hub = 0;
        for (int ms = 0; ms < endMs; ms += 10) {
            if (ms % 50 == 0) hub = Math.round(rps.applyAsDouble(ms) / STEP) * STEP;
            if (ms % 20 != 0) continue;
            ShooterLog.Dip dip = d.update(ms, target.applyAsDouble(ms), hub, false);
            if (dip != null) dips.add(dip);
        }
        return dips;
    }

    /** RPS lost at time ms: full depth for 50 ms, then recovering in a straight line over 200 ms. */
    private static double dipAt(int ms, int start, double depth) {
        int t = ms - start;
        return t < 0 || t > 250 ? 0 : t <= 50 ? depth : depth * (250 - t) / 200;
    }

    @Test
    public void eachDipIsFoundOnceWithItsSizeAndTiming() {
        for (double depth = 2; depth <= 8; depth += 0.5) {
            double d = depth;
            List<ShooterLog.Dip> dips = detect(ms -> 40, ms -> 40 - dipAt(ms, 1000, d) - dipAt(ms, 1600, d) - dipAt(ms, 2300, d), 3500);
            assertEquals("depth " + depth, 3, dips.size());
            // Back within 0.75 RPS of the target on the way up.
            double recovery = 250 - 200 * 0.75 / depth;
            for (ShooterLog.Dip dip : dips) {
                assertEquals(depth, dip.depthRps, STEP);
                assertEquals(recovery, dip.recoveryMs, 60);
            }
            assertEquals(-1, dips.get(0).sinceLastDipMs);
            assertEquals(600, dips.get(1).sinceLastDipMs, 60);
            assertEquals(700, dips.get(2).sinceLastDipMs, 60);
        }
    }

    @Test
    public void oneBadReadingIsNotADip() {
        assertEquals(0, detect(ms -> 40, ms -> ms == 1000 || ms == 2000 ? 35 : 40, 3000).size());
    }

    /** A real control loop on simulated wheels; kicks take RPS away the way a ball does. Returns the dips reported. */
    private static List<ShooterLog.Dip> shoot(int wheel, IntToDoubleFunction target, double kick, int... kickMs) {
        SimRig rig = SimRig.random(wheel);
        double kf = rig.trueKf(35);
        FlywheelTuning.Constants c = new FlywheelTuning.Constants(0, kf, rig.tau * kf / 0.16, 0);
        ShooterLog.DipDetector d = new ShooterLog.DipDetector();
        List<ShooterLog.Dip> dips = new ArrayList<>();
        rig.w = target.applyAsDouble(0);
        int next = 0;
        while (rig.ms < 7000) {
            double now = target.applyAsDouble((int) rig.ms);
            if (next < kickMs.length && rig.ms >= kickMs[next]) {
                rig.w -= kick;
                next++;
            }
            rig.drive(now, c);
            ShooterLog.Dip dip = d.update(rig.ms, now, rig.hubRps(), rig.lastPower() >= 0.999);
            if (dip != null) dips.add(dip);
            rig.endLoop();
        }
        return dips;
    }

    @Test
    public void findsBallDipsInARealLoopAndNoneWithoutBalls() {
        int found = 0, expected = 0;
        StringBuilder falseDips = new StringBuilder();
        for (int wheel = 1; wheel <= 40; wheel++) {
            for (double kick : new double[]{2, 3, 5, 8}) {
                found += shoot(wheel, ms -> 35, kick, 3000, 5000).size();
                expected += 2;
            }
            IntToDoubleFunction[] noBalls = {
                    ms -> 35, // steady
                    ms -> 28 + 0.002 * ms, // slow drive
                    ms -> 28 + 6 * Math.sin(ms / 900.0), // driving back and forth, up to 6.7 RPS/s
                    ms -> ms < 3000 ? 28 : 36, // a new goal
                    ms -> ms < 3000 ? 36 : ms < 5000 ? 28 : 36};
            for (int i = 0; i < noBalls.length; i++) {
                for (ShooterLog.Dip dip : shoot(wheel, noBalls[i], 0)) falseDips.append("wheel ").append(wheel).append(" case ").append(i).append(' ').append(dip).append('\n');
            }
        }
        System.out.println("dips found " + found + " of " + expected + ", false:\n" + falseDips);
        assertEquals(falseDips.toString(), 0, falseDips.length());
        assertEquals(expected, found);
    }

    @Test
    public void offNeverOpensAFile() {
        ShooterLog log = new ShooterLog(() -> {
            throw new AssertionError("log opened");
        });
        log.record(40, 39, 0.6, 0.6, 12.5, 1000);
    }

    @Test
    public void rowsAreWrittenOnceInAnyLocale() {
        ShooterConfig.SHOT_LOG = true;
        StringWriter out = new StringWriter();
        ShooterLog log = new ShooterLog(() -> out);
        Locale before = Locale.getDefault();
        try {
            Locale.setDefault(Locale.GERMANY);
            log.record(40, 39, 0.6, 0.62, 12.5, 1000);
            log.record(40, 39, 0.6, 0.62, 12.5, 1000); // a second shooter call in the same loop
            log.record(40, 39.5, 0.6, 0.62, 12.5, 1020);
        } finally {
            Locale.setDefault(before);
        }
        assertEquals(ShooterLog.HEADER + "\n1000,0,40.00,39.000,0.6000,0.6200,12.50\n1020,20,40.00,39.500,0.6000,0.6200,12.50\n", out.toString());
    }

    @Test
    public void aFailedWriteTurnsTheLogOffInsteadOfRetrying() {
        ShooterConfig.SHOT_LOG = true;
        int[] opened = {0};
        ShooterLog log = new ShooterLog(() -> {
            opened[0]++;
            return new Writer() {
                @Override public void write(char[] c, int off, int len) throws IOException { throw new IOException("full"); }
                @Override public void flush() { }
                @Override public void close() { }
            };
        });
        for (int ms = 0; ms < 100; ms += 20) log.record(40, 39, 0.6, 0.6, 12.5, ms);
        assertEquals(1, opened[0]);
        assertTrue(!ShooterConfig.SHOT_LOG);
    }
}
