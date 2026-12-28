package org.firstinspires.ftc.teamcode.kalipsorobotics.modules;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretAimingOffsetConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** Table interpolation, and that the turret trim really aims "as if from bearing + extra" at both Cells. */
public class TurretAimingOffsetLookupTest {
    private static final double TOL = 1e-6;
    private double[] savedData;
    private boolean savedEnabled;

    @Before
    public void save() {
        savedData = TurretAimingOffsetConfig.bearingOffsetData;
        savedEnabled = TurretAimingOffsetConfig.ENABLED;
        TurretAimingOffsetConfig.ENABLED = true;
        TurretAimingOffsetConfig.bearingOffsetData = new double[]{-60, -8, 0, 0, 30, 4, 60, 12};
    }

    @After
    public void restore() {
        TurretAimingOffsetConfig.bearingOffsetData = savedData;
        TurretAimingOffsetConfig.ENABLED = savedEnabled;
    }

    @Test
    public void interpolatesAndHoldsEnds() {
        assertEquals(0, TurretAimingOffsetLookup.extraBearingDeg(0), TOL);
        assertEquals(2, TurretAimingOffsetLookup.extraBearingDeg(15), TOL);
        assertEquals(8, TurretAimingOffsetLookup.extraBearingDeg(45), TOL);
        assertEquals(-4, TurretAimingOffsetLookup.extraBearingDeg(-30), TOL);
        assertEquals(12, TurretAimingOffsetLookup.extraBearingDeg(90), TOL);
        assertEquals(-8, TurretAimingOffsetLookup.extraBearingDeg(-90), TOL);
    }

    @Test
    public void emptyOrDisabledIsZero() {
        TurretAimingOffsetConfig.bearingOffsetData = new double[]{};
        assertEquals(0, TurretAimingOffsetLookup.extraBearingDeg(45), TOL);
        TurretAimingOffsetConfig.bearingOffsetData = new double[]{0, 5};
        assertEquals(5, TurretAimingOffsetLookup.extraBearingDeg(45), TOL);
        TurretAimingOffsetConfig.ENABLED = false;
        assertEquals(0, TurretAimingOffsetLookup.extraBearingDeg(45), TOL);
    }

    @Test
    public void trimAimsAsIfFromExtraBearing() {
        TurretAimingOffsetConfig.bearingOffsetData = new double[]{-45, -10, 45, 10};
        for (Point cell : new Point[]{ShooterConfig.TARGET_POINT_1, ShooterConfig.TARGET_POINT_2}) {
            for (double bearing : new double[]{45, -45}) {
                Point robot = atBearing(cell, bearing);
                double extra = Math.signum(bearing) * 10;
                assertEquals(bearing, TurretAutoAlign.hiveBearingDeg(cell, robot), TOL);
                double trimmed = aimDeg(robot, cell) + TurretAutoAlign.bearingTurretOffsetDeg(cell, robot);
                assertEquals(0, MathFunctions.angleWrapDeg(trimmed - aimDeg(atBearing(cell, bearing + extra), cell)), TOL);
            }
        }
    }

    @Test
    public void nonCellTargetGetsNoTrim() {
        assertEquals(0, TurretAutoAlign.bearingTurretOffsetDeg(new Point(500, 500), new Point(1000, 3000)), TOL);
    }

    /** A point 1500 mm out from the Cell at this bearing (inverse of hiveBearingDeg). */
    private static Point atBearing(Point cell, double bearingDeg) {
        int face = cell.getY() >= ShooterConfig.TARGET_POINT_2.getY() + 1 ? 1 : -1;
        double b = Math.toRadians(bearingDeg);
        return new Point(cell.getX() + 1500 * Math.sin(b), cell.getY() + face * 1500 * Math.cos(b));
    }

    private static double aimDeg(Point from, Point to) {
        return Math.toDegrees(Math.atan2(to.getY() - from.getY(), to.getX() - from.getX()));
    }
}
