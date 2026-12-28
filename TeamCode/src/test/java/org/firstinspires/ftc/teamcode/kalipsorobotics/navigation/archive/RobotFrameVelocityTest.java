package org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.archive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class RobotFrameVelocityTest {

    private double kS;

    @Before
    public void saveConfig() {
        kS = PurePursuitConfig.K_S;
    }

    @After
    public void restoreConfig() {
        PurePursuitConfig.K_S = kS;
    }

    private static double[] velocity(Position last, Position current, double dt) {
        return AdaptivePurePursuitAction.robotFrameVelocity(last, current, dt);
    }

    @Test
    public void drivingForward_isAllForward_atAnyHeading() {
        for (double heading = -Math.PI; heading < Math.PI; heading += Math.PI / 6) {
            Position last = new Position(100, 200, heading);
            Position current = new Position(100 + 10 * Math.cos(heading), 200 + 10 * Math.sin(heading), heading);
            double[] v = velocity(last, current, 0.01);
            assertEquals(1000, v[0], 1e-6);
            assertEquals(0, v[1], 1e-6);
            assertEquals(0, v[2], 1e-9);
        }
    }

    @Test
    public void strafing_isAllSideways_matchingTargetPositionFrame() {
        // targetPosition(): y_r = -sin(a)*dx + cos(a)*dy, so at heading 0 a +y field move is +y_r.
        double[] v = velocity(new Position(0, 0, 0), new Position(0, 10, 0), 0.01);
        assertEquals(0, v[0], 1e-6);
        assertEquals(1000, v[1], 1e-6);
    }

    @Test
    public void turning_givesWheelSpeedWithTheSameSignAsTheHeadingChange() {
        double dTheta = Math.toRadians(5);
        double[] v = velocity(new Position(0, 0, 0), new Position(0, 0, dTheta), 0.01);
        assertEquals(dTheta / 0.01 * PurePursuitConfig.kOmega(), v[2], 1e-6);
        assertTrue(v[2] > 0);
    }

    @Test
    public void turningAcrossPlusMinus180_isASmallTurnNotAFullCircle() {
        double[] v = velocity(new Position(0, 0, Math.toRadians(179)), new Position(0, 0, Math.toRadians(-179)), 0.01);
        assertEquals(Math.toRadians(2) / 0.01 * PurePursuitConfig.kOmega(), v[2], 1e-6);
    }

    @Test
    public void positionJump_isClamped() {
        double[] v = velocity(new Position(0, 0, 0), new Position(500, -500, 0), 0.001);
        double limit = 1.5 * PurePursuitConfig.MAX_WHEEL_VELOCITY;
        assertEquals(limit, v[0], 1e-9);
        assertEquals(-limit, v[1], 1e-9);
    }

    @Test
    public void badInput_givesZeros() {
        double[] zeroDt = velocity(new Position(0, 0, 0), new Position(10, 0, 0), 0);
        double[] nan = velocity(new Position(0, 0, 0), new Position(Double.NaN, 0, 0), 0.01);
        for (double[] v : new double[][] {zeroDt, nan}) {
            assertEquals(0, v[0], 0);
            assertEquals(0, v[1], 0);
            assertEquals(0, v[2], 0);
        }
    }

    @Test
    public void staticFriction_followsTheWheelDirection() {
        PurePursuitConfig.K_S = 0.2;
        assertEquals(0.2, AdaptivePurePursuitAction.staticFrictionPower(800), 1e-12);
        assertEquals(-0.2, AdaptivePurePursuitAction.staticFrictionPower(-800), 1e-12);
    }

    @Test
    public void staticFriction_fadesToZeroNearZeroSpeed() {
        PurePursuitConfig.K_S = 0.2;
        assertEquals(0, AdaptivePurePursuitAction.staticFrictionPower(0), 0);
        assertEquals(0.1, AdaptivePurePursuitAction.staticFrictionPower(25), 1e-12);
        assertEquals(-0.1, AdaptivePurePursuitAction.staticFrictionPower(-25), 1e-12);
    }
}
