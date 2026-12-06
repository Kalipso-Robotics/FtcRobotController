package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.BufferedReader;
import java.io.StringReader;
import java.io.StringWriter;

public class ShooterILCTest {
    private static final double KF = 0.0158;
    private StringWriter log;
    private ShooterILC ilc;

    @Before
    public void setUp() {
        ShooterConfig.ILC_PLAYBACK = true;
        ShooterConfig.ILC_LOG = false;
        ShooterConfig.ILC_MAX_POWER = 0.15;
        log = new StringWriter();
        double[] u = new double[80];
        u[10] = 0.2;
        u[11] = 50; // clamps
        ilc = new ShooterILC(u, () -> log);
    }

    @After
    public void tearDown() {
        ShooterConfig.ILC_PLAYBACK = false;
        ShooterConfig.ILC_LOG = false;
    }

    @Test
    public void midWindowBinGivesUTimesFeedforward() {
        ShooterILC.markFeed(1000);
        assertEquals(0.2 * KF * 40, ilc.correction(40, KF, 1000 + 10 * ShooterILC.BIN_MS + 5), 1e-12);
    }

    @Test
    public void clampsAtMaxPower() {
        ShooterILC.markFeed(1000);
        assertEquals(0.15, ilc.correction(40, KF, 1000 + 11 * ShooterILC.BIN_MS), 1e-12);
    }

    @Test
    public void zeroWhenOffNoMarkOrOutOfWindow() {
        assertEquals(0, ilc.correction(40, KF, 1210), 0); // no mark (reset by the constructor)
        ShooterILC.markFeed(1000);
        assertEquals(0, ilc.correction(40, KF, 999), 0);
        assertEquals(0, ilc.correction(40, KF, 1000 + 80 * ShooterILC.BIN_MS), 0);
        ShooterConfig.ILC_PLAYBACK = false;
        assertEquals(0, ilc.correction(40, KF, 1210), 0);
    }

    @Test
    public void flagsOffWritesNoFile() {
        ShooterILC noFile = new ShooterILC(new double[80], () -> {
            throw new AssertionError("log opened");
        });
        noFile.record(40, 39, 0.6, 0.6, 12.5, 1000); // ILC_LOG off: the supplier must never run
    }

    @Test
    public void duplicateTimestampRowSkipped() {
        ShooterConfig.ILC_LOG = true;
        ilc.record(40, 39, 0.6, 0.62, 12.5, 1000);
        ilc.record(40, 39, 0.6, 0.62, 12.5, 1000);
        ilc.record(40, 39.5, 0.6, 0.62, 12.5, 1020);
        String[] lines = log.toString().split("\n");
        assertEquals(3, lines.length); // header + 2 rows
        assertEquals(ShooterILC.HEADER, lines[0]);
    }

    @Test
    public void parseReadsBinUAndMalformedGivesZeros() {
        double[] u = ShooterILC.parse(new BufferedReader(new StringReader("bin,u\n0,0.1\n2,-0.05\n")));
        assertArrayEquals(new double[]{0.1, 0, -0.05}, u, 1e-12);
        assertEquals(ShooterILC.DEFAULT_BINS, ShooterILC.parse(new BufferedReader(new StringReader("bin,u\nx,y\n"))).length);
        assertEquals(0, sum(ShooterILC.parse(new BufferedReader(new StringReader("bin,u\nx,y\n")))), 0);
        assertEquals(0, sum(ShooterILC.parse(null)), 0); // missing profile
    }

    private static double sum(double[] a) {
        double s = 0;
        for (double v : a) s += Math.abs(v);
        return s;
    }
}
