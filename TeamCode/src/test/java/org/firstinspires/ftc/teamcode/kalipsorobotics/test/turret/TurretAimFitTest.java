package org.firstinspires.ftc.teamcode.kalipsorobotics.test.turret;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/** TurretAimFit recovers a known error from made-up sightings, and picks the right explanation for it. */
public class TurretAimFitTest {
    private static final double TX = 1456.9, TY = 2087.0;
    private static final double X = 640.3, Y = 3419.0;
    private static final double[] HEADINGS_DEG = {0, 40, 80, -40, -80, -120, -160, 180};
    private static final double CFG_PX = 5.6, CFG_PY = 0;

    /** Turret angle for a pivot at (px, py) in the robot frame, same math as TurretAutoAlign. */
    private static double aimDeg(double x, double y, double thetaRad, double px, double py) {
        double pivotX = x + px * Math.cos(thetaRad) - py * Math.sin(thetaRad);
        double pivotY = y + px * Math.sin(thetaRad) + py * Math.cos(thetaRad);
        return TurretAimFit.wrapDeg(Math.toDegrees(Math.atan2(TY - pivotY, TX - pivotX) - thetaRad));
    }

    private interface Truth {
        double manualFor(double computedDeg, double thetaRad);
    }

    private static List<TurretAimFit.Sample> samples(Truth truth) {
        List<TurretAimFit.Sample> list = new ArrayList<>();
        for (double h : HEADINGS_DEG) {
            double theta = Math.toRadians(h);
            double computed = aimDeg(X, Y, theta, CFG_PX, CFG_PY);
            list.add(new TurretAimFit.Sample(X, Y, theta, TX, TY, computed, truth.manualFor(computed, theta)));
        }
        return list;
    }

    @Test
    public void wrapDeg_staysInRange() {
        assertEquals(-170, TurretAimFit.wrapDeg(190), 1e-9);
        assertEquals(170, TurretAimFit.wrapDeg(-190), 1e-9);
        assertEquals(0, TurretAimFit.wrapDeg(360), 1e-9);
        assertEquals(-180, TurretAimFit.wrapDeg(180), 1e-9);
    }

    @Test
    public void constantOffset_isRecovered_andBeatsTheOthers() {
        List<TurretAimFit.Sample> s = samples((computed, theta) -> computed + 4);
        TurretAimFit.ConstantFit c = TurretAimFit.fitConstant(s);
        assertEquals(4, c.offsetDeg, 1e-9);
        assertEquals(0, c.rmsDeg, 1e-9);
        assertEquals(4, c.rawRmsDeg, 1e-9);
        TurretAimFit.ScaleFit sc = TurretAimFit.fitScale(s);
        assertTrue(sc.valid);
        assertEquals(1.0, sc.slope, 1e-9);
    }

    @Test
    public void scaleError_isRecovered_andConstantCannotExplainIt() {
        List<TurretAimFit.Sample> s = samples((computed, theta) -> 1.03 * computed + 1);
        TurretAimFit.ScaleFit sc = TurretAimFit.fitScale(s);
        assertTrue(sc.valid);
        assertEquals(1.03, sc.slope, 1e-6);
        assertEquals(1.0, sc.offsetDeg, 1e-6);
        assertTrue(sc.rmsDeg < 1e-6);
        assertTrue("a constant offset cannot explain a scale error", TurretAimFit.fitConstant(s).rmsDeg > 2);
    }

    @Test
    public void pivotError_isRecovered_andScaleCannotExplainIt() {
        // The real pivot is 76 mm behind the odometry point, the code thinks 5.6 mm ahead; plus a 2 deg zero offset.
        List<TurretAimFit.Sample> s = samples((computed, theta) ->
                TurretAimFit.wrapDeg(aimDeg(X, Y, theta, -76, 0) + 2));
        TurretAimFit.PivotFit p = TurretAimFit.fitPivot(s);
        assertEquals(-76, p.pivotX, 1.0);
        assertEquals(0, p.pivotY, 1.0);
        assertEquals(2, p.offsetDeg, 0.1);
        assertTrue(p.rmsDeg < 0.05);
        assertTrue("a constant offset cannot explain a pivot error", TurretAimFit.fitConstant(s).rmsDeg > 1);
        assertTrue("a scale error does worse than the pivot fit", TurretAimFit.fitScale(s).rmsDeg > p.rmsDeg * 5);
    }

    private static List<TurretAimFit.Sample> threeSightings(Truth truth) {
        List<TurretAimFit.Sample> list = new ArrayList<>();
        for (double h : new double[]{0, 180, 90}) { // A, B, and the optional third
            double theta = Math.toRadians(h);
            double computed = aimDeg(X, Y, theta, CFG_PX, CFG_PY);
            list.add(new TurretAimFit.Sample(X, Y, theta, TX, TY, computed, truth.manualFor(computed, theta)));
        }
        return list;
    }

    @Test
    public void threeSightings_scaleError_isNamedScale() {
        List<TurretAimFit.Sample> s = threeSightings((computed, theta) -> 1.03 * computed + 1);
        assertTrue(TurretAimFit.fitScale(s).rmsDeg < 0.01);
        assertTrue("a pivot along the axis cannot explain a scale error", TurretAimFit.fitAxisPivot(s).rmsDeg > 0.5);
    }

    @Test
    public void threeSightings_pivotError_isNamedPivot() {
        List<TurretAimFit.Sample> s = threeSightings((computed, theta) ->
                TurretAimFit.wrapDeg(aimDeg(X, Y, theta, -76, 0) + 2));
        TurretAimFit.PivotFit p = TurretAimFit.fitAxisPivot(s);
        assertEquals(-76, p.pivotX, 0.5);
        assertEquals(2, p.offsetDeg, 0.1);
        assertTrue(p.rmsDeg < 0.05);
        assertTrue("a scale error cannot explain a pivot error", TurretAimFit.fitScale(s).rmsDeg > 0.5);
    }

    @Test
    public void twoSightings_solveBothExplanations_exactly() {
        List<TurretAimFit.Sample> s = threeSightings((computed, theta) ->
                TurretAimFit.wrapDeg(aimDeg(X, Y, theta, -76, 0) + 2));
        TurretAimFit.TwoPoint r = TurretAimFit.fitTwoPoints(s.get(0), s.get(1));
        assertEquals(-76, r.pivotX, 0.5);
        assertTrue(r.pivotResidualDeg < 0.05);
        assertTrue(r.scaleValid);
        assertTrue(Math.abs(r.deltaErrDeg) > 0.7);
        TurretAimFit.TwoPoint same = TurretAimFit.fitTwoPoints(
                new TurretAimFit.Sample(X, Y, 0, TX, TY, -58, -54), new TurretAimFit.Sample(X, Y, Math.PI, TX, TY, 122, 126));
        assertEquals(0, same.deltaErrDeg, 1e-9);
    }

    @Test
    public void scaleFit_needsSpreadInTheTurretAngle() {
        List<TurretAimFit.Sample> s = new ArrayList<>();
        for (int i = 0; i < 5; i++) {
            s.add(new TurretAimFit.Sample(X, Y, 0, TX, TY, -58, -58)); // same angle every time
        }
        assertTrue(!TurretAimFit.fitScale(s).valid);
    }
}
