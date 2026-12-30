package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.CollisionAvoidConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.RobotFootprint;
import org.junit.Test;

public class CollisionAvoidTest {
    private static final double C = FieldConfig.FIELD_MM / 2;
    private static final double LOW_X = C - CollisionAvoidConfig.ZONE_OFFSET_X_MM;
    private static final double HIGH_X = C + CollisionAvoidConfig.ZONE_OFFSET_X_MM;
    private static final double LOW_Y = C - CollisionAvoidConfig.ZONE_OFFSET_Y_MM;
    private static final double R = CollisionAvoidConfig.ZONE_RADIUS_MM;
    private static final double HALF_WIDTH = RobotFootprint.WIDTH_MM / 2;

    private static double error(double x, double y, double deg, double vy) {
        return CollisionAvoid.xErrorMm(new Position(x, y, Math.toRadians(deg)), vy);
    }

    @Test
    public void straightThroughTheMiddle_isClear() {
        for (double y = 300; y < FieldConfig.FIELD_MM - 300; y += 20) {
            assertEquals(0, error(C, y, 90, 2), 1e-9);
        }
    }

    @Test
    public void overlap_isExactlyTheMoveThatClears() {
        // Facing +y with one side 50 mm into the zone: the arc from inside, the flat side from outside
        double inside = LOW_X + R + HALF_WIDTH - 50;
        assertEquals(50, error(inside, LOW_Y, 90, 0), 0.01);
        assertEquals(0, error(inside + 50.1, LOW_Y, 90, 0), 1e-9);
        double outside = LOW_X - HALF_WIDTH + 50;
        assertEquals(-50, error(outside, LOW_Y, 90, 0), 0.01);
        assertEquals(0, error(outside - 50.1, LOW_Y, 90, 0), 1e-9);
    }

    @Test
    public void allFourZones_pushAwayAndMatchUnderHalfTurn() {
        for (double[] p : new double[][]{{LOW_X + 300, LOW_Y}, {LOW_X - 100, LOW_Y}, {HIGH_X + 100, LOW_Y}, {HIGH_X - 300, LOW_Y}}) {
            double e = error(p[0], p[1], 30, 0);
            assertTrue(e * (p[0] - (p[0] < C ? LOW_X : HIGH_X)) > 0);
            assertEquals(-e, error(2 * C - p[0], 2 * C - p[1], 210, 0), 1e-6);
        }
    }

    @Test
    public void pushesTheShorterWayOut() {
        assertTrue(error(LOW_X + 100, LOW_Y - R, 90, 0) < 0);
        assertTrue(error(LOW_X + 200, LOW_Y - R, 90, 0) > 0);
    }

    @Test
    public void middleOfALeg_isCovered() {
        assertTrue(error(HIGH_X + 100, C, 90, 0) > 0);
        assertTrue(error(LOW_X - 100, C, 90, 0) < 0);
    }

    @Test
    public void headingChangesTheOverlap() {
        double x = LOW_X - 200; // clear sideways on (half width 168), touching nose first (252)
        assertEquals(0, error(x, LOW_Y, 90, 0), 1e-9);
        assertTrue(error(x, LOW_Y, 0, 0) < 0);
    }

    @Test
    public void yVelocity_seesTheZoneEarly_onlyWhenDrivingAtIt() {
        double x = LOW_X + 200;
        double y = LOW_Y - R - RobotFootprint.FRONT_MM - 100;
        assertEquals(0, error(x, y, 90, 0), 1e-9);
        assertEquals(0, error(x, y, 90, -1), 1e-9);
        assertTrue(error(x, y, 90, 1) > 0);
    }

    @Test
    public void power_pushesAwayFromTheZoneAndIsClamped() {
        CollisionAvoid avoid = new CollisionAvoid();
        assertEquals(0, avoid.xPower(new Position(C, 400, 0), 0), 0);
        double p = avoid.xPower(new Position(LOW_X - 20, LOW_Y, Math.PI / 2), 0);
        assertEquals(-CollisionAvoidConfig.MAX_POWER, p, 1e-9);
    }
}
