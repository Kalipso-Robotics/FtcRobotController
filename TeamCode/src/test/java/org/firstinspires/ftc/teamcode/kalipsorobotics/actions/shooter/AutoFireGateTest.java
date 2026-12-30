package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.AutoFireConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.junit.Test;

public class AutoFireGateTest {
    private static final double A = FieldConfig.FIELD_MM;
    private static final Point CELL_A = ShooterConfig.TARGET_POINT_1;
    private static final Point CELL_B = ShooterConfig.TARGET_POINT_2;
    private static final Position GOOD = new Position(1500, 400, 0);

    private static boolean inZoneB(double x, double y) {
        return AutoFireGate.inZone(new Position(x, y, 0), CELL_B, 0);
    }

    private static String start(double speed, double spin, double turretDeg, boolean aligned, boolean rps) {
        return AutoFireGate.startBlock(GOOD, CELL_B, speed, spin, turretDeg, aligned, rps);
    }

    @Test
    public void zone_hasEveryEdgeOfTheSketch() {
        assertTrue(inZoneB(1500, 400));
        assertFalse("behind the wall", inZoneB(1500, -10));
        // the same straight edge right under the goal and far to the side
        double edgeY = CELL_B.getY() - AutoFireConfig.MIN_DISTANCE_MM - TurretConfig.ROBOT_REL_TURRET_POINT.getY();
        for (double x : new double[]{CELL_B.getX(), 2500}) {
            assertTrue("before the tangent line", inZoneB(x, edgeY - 10));
            assertFalse("past the tangent line", inZoneB(x, edgeY + 10));
        }
        assertFalse("left of the diagonal", inZoneB(390, 400));
        assertFalse("right of the diagonal", inZoneB(A - 390, 400));
        assertFalse("closer than 850 mm", inZoneB(1500, 850));
    }

    @Test
    public void zone_isMirroredForCellA() {
        assertTrue(AutoFireGate.inZone(new Position(1500, A - 400, 0), CELL_A, 0));
        assertFalse("Cell B's zone is not Cell A's", AutoFireGate.inZone(GOOD, CELL_A, 0));
        assertFalse(AutoFireGate.inZone(new Position(390, A - 400, 0), CELL_A, 0));
        double edgeY = CELL_A.getY() + AutoFireConfig.MIN_DISTANCE_MM - TurretConfig.ROBOT_REL_TURRET_POINT.getY();
        assertTrue("before the tangent line", AutoFireGate.inZone(new Position(2500, edgeY + 10, 0), CELL_A, 0));
        assertFalse("past the tangent line", AutoFireGate.inZone(new Position(2500, edgeY - 10, 0), CELL_A, 0));
    }

    @Test
    public void start_isBlockedByEachConditionAlone() {
        assertNull(start(0, 0, 90, true, true));
        assertEquals("driving", start(500, 0, 90, true, true));
        assertEquals("driving", start(Double.NaN, 0, 90, true, true));
        assertEquals("spinning", start(0, -60, 90, true, true));
        assertEquals("turret near wrap", start(0, 0, TurretConfig.MAX_TURRET_DEG - 5, true, true));
        assertEquals("turret near wrap", start(0, 0, TurretConfig.MIN_TURRET_DEG + 5, true, true));
        assertEquals("turret not aligned", start(0, 0, 90, false, true));
        assertEquals("flywheel RPS", start(0, 0, 90, true, false));
    }

    @Test
    public void feeding_isCutOffWhenTheRobotTurnsUnderTheLockedTurret() {
        double offsetDeg = TurretConfig.TURRET_OFFSET_DEG + TurretAutoAlign.bearingTurretOffsetDeg(CELL_B, GOOD.toPoint());
        double lockedDeg = Math.toDegrees(TurretAutoAlign.calculateTargetAngleRad(CELL_B, GOOD, offsetDeg));
        assertNull(AutoFireGate.continueBlock(GOOD, CELL_B, 0, 0, lockedDeg));
        assertNull("the same angle one turn on", AutoFireGate.continueBlock(GOOD, CELL_B, 0, 0, lockedDeg - 360));
        Position turned = new Position(GOOD.getX(), GOOD.getY(), Math.toRadians(8));
        assertEquals("aim off", AutoFireGate.continueBlock(turned, CELL_B, 0, 0, lockedDeg));
        assertEquals("driving", AutoFireGate.continueBlock(GOOD, CELL_B, 600, 0, lockedDeg));
        assertEquals("left zone", AutoFireGate.continueBlock(new Position(1500, 1000, 0), CELL_B, 0, 0, lockedDeg));
    }
}
