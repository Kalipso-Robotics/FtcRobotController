package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShooterRun;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.junit.Test;

/** The aim math in TurretAutoAlign: field point + robot pose -> turret angle (turret + = same way as + heading). */
public class TurretAutoAlignTest {

    /** Aim from the turret pivot: the target is given relative to (x, y), moved along with the pivot offset at this heading. */
    private static double aimDeg(Point target, double x, double y, double headingDeg, double offsetDeg) {
        Position robot = new Position(x, y, Math.toRadians(headingDeg));
        Point pivot = Turret.launcherPoint(robot);
        Point fromPivot = new Point(target.getX() + pivot.getX() - x, target.getY() + pivot.getY() - y);
        return Math.toDegrees(TurretAutoAlign.calculateTargetAngleRad(fromPivot, robot, offsetDeg));
    }

    @Test
    public void aimsFromThePivotNotTheRobotCenter() {
        // Target 1000 mm straight ahead of the pivot is 0 deg; the same point seen from the robot center would not be.
        Point pivot = Turret.launcherPoint(new Position(0, 0, 0));
        assertEquals(0, Math.toDegrees(TurretAutoAlign.calculateTargetAngleRad(
                new Point(pivot.getX() + 1000, pivot.getY()), new Position(0, 0, 0), 0)), 1e-9);
    }

    @Test
    public void targetStraightAhead_isZero() {
        assertEquals(0, aimDeg(new Point(1000, 0), 0, 0, 0, 0), 1e-9);
    }

    @Test
    public void targetOnPlusYSide_isPlus90() {
        assertEquals(90, aimDeg(new Point(0, 1000), 0, 0, 0, 0), 1e-9);
    }

    @Test
    public void robotTurnedToFaceTarget_isZero() {
        assertEquals(0, aimDeg(new Point(0, 1000), 0, 0, 90, 0), 1e-9);
    }

    @Test
    public void offsetIsAdded() {
        assertEquals(2, aimDeg(new Point(1000, 0), 0, 0, 0, 2), 1e-9);
        assertEquals(92, aimDeg(new Point(0, 1000), 0, 0, 0, 2), 1e-9);
    }

    /** The logged aim point: no trim = the Cell itself; aiming at it with no trim = aiming at the Cell with the trim; same distance. */
    @Test
    public void offsetTargetPoint_isWhereTheTrimmedTurretPoints() {
        Position robot = new Position(3349, 182, Math.toRadians(-100));
        Point cell = ShooterConfig.TARGET_POINT_2;
        assertEquals(0, TurretAutoAlign.offsetTargetPoint(cell, robot, 0).distanceTo(cell), 1e-6);
        for (double offsetDeg : new double[]{-7, 3}) {
            Point aim = TurretAutoAlign.offsetTargetPoint(cell, robot, offsetDeg);
            assertEquals(TurretAutoAlign.calculateTargetAngleRad(cell, robot, offsetDeg),
                    TurretAutoAlign.calculateTargetAngleRad(aim, robot, 0), 1e-9);
            Point pivot = Turret.launcherPoint(robot);
            assertEquals(pivot.distanceTo(cell), pivot.distanceTo(aim), 1e-6);
        }
    }

    @Test
    public void resultIsAlwaysWithinPlusMinus180() {
        for (int h = -720; h <= 720; h += 15) {
            for (int a = 0; a < 360; a += 15) {
                Point target = new Point(1000 * Math.cos(Math.toRadians(a)), 1000 * Math.sin(Math.toRadians(a)));
                double deg = aimDeg(target, 0, 0, h, 0);
                assertTrue("h=" + h + " a=" + a + " -> " + deg, deg >= -180 - 1e-9 && deg <= 180 + 1e-9);
            }
        }
    }

    /** RPSPredictionDataCollector and ShooterRun: the Cell on the robot's end, distance from the turret pivot. */
    @Test
    public void shotDistance_isFromThePivotToTheCellOnTheRobotsEnd() {
        checkDistance(FieldConfig.CORNER_ZERO_POSITION, ShooterConfig.TARGET_POINT_2);
        checkDistance(FieldConfig.FAR_CORNER_ZERO_POSITION, ShooterConfig.TARGET_POINT_2);
        checkDistance(new Position(193, 3315, Math.PI / 2), ShooterConfig.TARGET_POINT_1);
        checkDistance(new Position(3349, 182, Math.toRadians(-1.3)), ShooterConfig.TARGET_POINT_2); // logged shot, 2026-11-23
        assertEquals(2242.0, ShooterRun.getDistanceToTargetFromCurrentPos(SharedData.getTargetPoint()), 1); // was 2237.56 from the centre
        SharedData.resetOdometryWheelIMUPosition();
    }

    private static void checkDistance(Position robot, Point expectedCell) {
        for (int i = 0; i < ShooterConfig.TARGET_CHECK_EVERY_N_LOOPS; i++) { // the target is re-picked once per N updates
            SharedData.setOdometryWheelIMUPosition(new Position(robot));
        }
        Point cell = SharedData.getTargetPoint();
        assertEquals(expectedCell.getY(), cell.getY(), 1e-9);
        double pivotX = robot.getX() + 5.6 * Math.cos(robot.getTheta());
        double pivotY = robot.getY() + 5.6 * Math.sin(robot.getTheta());
        assertEquals(Math.hypot(cell.getX() - pivotX, cell.getY() - pivotY),
                ShooterRun.getDistanceToTargetFromCurrentPos(cell), 1e-6);
    }

    /** RedDecideAuto drives to the launch point facing the Cell (driveTo faceToward), so the turret barely turns. */
    @Test
    public void atLaunchPointFacingCell_isAboutZero() {
        checkFacing(FieldConfig.aLaunchPoint, ShooterConfig.TARGET_POINT_1);
        checkFacing(FieldConfig.bLaunchPoint, ShooterConfig.TARGET_POINT_2);
    }

    private static void checkFacing(Point launch, Point target) {
        double headingDeg = Math.toDegrees(Math.atan2(target.getY() - launch.getY(), target.getX() - launch.getX()));
        assertEquals(0, aimDeg(target, launch.getX(), launch.getY(), headingDeg, 0), 1e-9);
        // 10 deg heading error at the end of the drive -> turret corrects by -10 deg.
        assertEquals(-10, aimDeg(target, launch.getX(), launch.getY(), headingDeg + 10, 0), 1e-9);
    }

    /** Finding 3: a target just behind flips from +179 to -179 as it crosses straight back (a full-turn swing request). */
    @Test
    public void targetBehind_flipsSignAcrossStraightBack() {
        double left = aimDeg(new Point(-1000, 17.45), 0, 0, 0, 0);   // ~1 deg to the +y side of straight back
        double right = aimDeg(new Point(-1000, -17.45), 0, 0, 0, 0); // ~1 deg to the -y side
        assertEquals(179, left, 0.01);
        assertEquals(-179, right, 0.01);
    }

    /** Robot 1000 mm from the Cell center at this bearing (0 = straight out of the opening, + = high-x side). */
    private static Point atBearing(Point cell, int faceSign, double bearingDeg) {
        double b = Math.toRadians(bearingDeg);
        return new Point(cell.getX() + 1000 * Math.sin(b), cell.getY() + faceSign * 1000 * Math.cos(b));
    }

    @Test
    public void hiveAim_slidesWithBearing_cappedAndMirroredForCellB() {
        Point a = ShooterConfig.TARGET_POINT_1, b = ShooterConfig.TARGET_POINT_2;
        double low = ShooterConfig.AIM_CORNER_LOW_DEG, high = ShooterConfig.AIM_CORNER_HIGH_DEG;
        // straight out: center; corners: full slide; half way: half; past the corner: held
        assertEquals(a.getX(), TurretAutoAlign.hiveAimX(atBearing(a, 1, 0), a, 1, -5, -30), 1e-6);
        assertEquals(a.getX() - 30, TurretAutoAlign.hiveAimX(atBearing(a, 1, high), a, 1, -5, -30), 1e-6);
        assertEquals(a.getX() - 15, TurretAutoAlign.hiveAimX(atBearing(a, 1, high / 2), a, 1, -5, -30), 1e-6);
        assertEquals(a.getX() - 30, TurretAutoAlign.hiveAimX(atBearing(a, 1, 85), a, 1, -5, -30), 1e-6);
        assertEquals(a.getX() - 5, TurretAutoAlign.hiveAimX(atBearing(a, 1, low), a, 1, -5, -30), 1e-6);
        assertEquals(a.getX() - 5, TurretAutoAlign.hiveAimX(atBearing(a, 1, -85), a, 1, -5, -30), 1e-6);
        // Cell B faces -y: the same physical side gets the same slide
        assertEquals(b.getX() - 30, TurretAutoAlign.hiveAimX(atBearing(b, -1, high), b, -1, -5, -30), 1e-6);
        assertEquals(b.getX() - 5, TurretAutoAlign.hiveAimX(atBearing(b, -1, low), b, -1, -5, -30), 1e-6);
        // cap: a typo'd offset still keeps the ball inside the opening
        assertEquals(a.getX() - ShooterConfig.AIM_MAX_DX_MM, TurretAutoAlign.hiveAimX(atBearing(a, 1, high), a, 1, 0, -1000), 1e-6);
        assertEquals(a.getX() + ShooterConfig.AIM_MAX_DX_MM, TurretAutoAlign.hiveAimX(atBearing(a, 1, low), a, 1, 1000, 0), 1e-6);
        // only exact Cell targets slide; y never changes
        Point pass = new Point(a.getX(), a.getY() - 50);
        assertEquals(pass, TurretAutoAlign.hiveAimPoint(pass, atBearing(a, 1, high)));
        assertEquals(a.getY(), TurretAutoAlign.hiveAimPoint(a, atBearing(a, 1, high)).getY(), 1e-9);
        assertEquals(a.getX() + ShooterConfig.AIM_A_HIGH_DX_MM, TurretAutoAlign.hiveAimPoint(a, atBearing(a, 1, high)).getX(), 1e-6);
        // an already-slid point (RPSPredictionDataCollector hands one to the turret) is never slid again
        Point slid = TurretAutoAlign.hiveAimPoint(a, atBearing(a, 1, high));
        assertEquals(slid, TurretAutoAlign.hiveAimPoint(slid, atBearing(a, 1, high)));
        // a copy of the Cell point (ShootSecondAuto builds one) still slides
        assertEquals(slid.getX(), TurretAutoAlign.hiveAimPoint(new Point(a.getX(), a.getY()), atBearing(a, 1, high)).getX(), 1e-9);
    }
}
