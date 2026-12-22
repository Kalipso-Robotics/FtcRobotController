package org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.archive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class AccelerationFeedforwardTest {

    private double kA;
    private double kV;

    @Before
    public void saveConfig() {
        kA = PurePursuitConfig.K_A;
        kV = PurePursuitConfig.K_V;
    }

    @After
    public void restoreConfig() {
        PurePursuitConfig.K_A = kA;
        PurePursuitConfig.K_V = kV;
    }

    @Test
    public void straightMove_givesEveryWheelTheFullAcceleration() {
        assertEquals(-2250, AdaptivePurePursuitAction.wheelAcceleration(1000, 1000, -2250), 1e-9);
    }

    @Test
    public void wheelDrivingBackward_getsTheOppositeSign() {
        assertEquals(2250, AdaptivePurePursuitAction.wheelAcceleration(-1000, 1000, -2250), 1e-9);
    }

    @Test
    public void diagonalMove_givesNothingToTheWheelsThatDoNotTranslate() {
        double v = 1000 / Math.sqrt(2);
        assertEquals(0, AdaptivePurePursuitAction.wheelAcceleration(v - v, 1000, -2250), 1e-9);
        assertEquals(-2250 * Math.sqrt(2), AdaptivePurePursuitAction.wheelAcceleration(v + v, 1000, -2250), 1e-6);
    }

    @Test
    public void zeroSpeed_givesNoAcceleration() {
        assertEquals(0, AdaptivePurePursuitAction.wheelAcceleration(0, 0, -2250), 0);
    }

    @Test
    public void finalApproachAtSpeed_usesTheStoppingDeceleration() {
        assertEquals(-PurePursuitConfig.stoppingAccel(), AdaptivePurePursuitAction.stoppingFeedforwardAccel(1500), 1e-9);
    }

    @Test
    public void finalApproach_neverOutweighsTheVelocityFeedforward() {
        PurePursuitConfig.K_V = 0.00032;
        PurePursuitConfig.K_A = 0.00008;
        for (double v = 0; v <= 2000; v += 50) {
            double feedforward = PurePursuitConfig.K_V * v
                    + PurePursuitConfig.K_A * AdaptivePurePursuitAction.stoppingFeedforwardAccel(v);
            assertTrue("feedforward pushes away from the target at " + v + " mm/s", feedforward >= -1e-12);
        }
    }

    @Test
    public void finalApproachWithNoKa_stillReportsTheStoppingDeceleration() {
        PurePursuitConfig.K_A = 0;
        assertEquals(-PurePursuitConfig.stoppingAccel(), AdaptivePurePursuitAction.stoppingFeedforwardAccel(100), 1e-9);
    }
}
