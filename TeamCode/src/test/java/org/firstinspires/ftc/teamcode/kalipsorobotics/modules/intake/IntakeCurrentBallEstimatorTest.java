package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Settled currents measured on 2026-12-24 (BallCountTest), not the ones the formula would give. */
public class IntakeCurrentBallEstimatorTest {
    private static int settled(IntakeSide from, double frontMA, double backMA) {
        IntakeCurrentBallEstimator estimator = new IntakeCurrentBallEstimator();
        for (int ms = 0; ms <= 1500; ms += 25) {
            estimator.update(ms < 300 ? 5000 : frontMA, ms < 300 ? 5000 : backMA, true, ms);
        }
        return estimator.getBalls(from);
    }

    @Test
    public void measuredCurrents_giveTheRealCount_andFourReadsAsThree() {
        double[][] front = {{1509, 1436}, {2328, 2625}, {3880, 2512}, {5374, 2679}, {5282, 2839}};
        double[][] back = {{1478, 1622}, {2460, 2490}, {8222, 3503}, {8507, 5052}, {7978, 4953}};
        for (int balls = 0; balls <= 4; balls++) {
            assertEquals("front " + balls, Math.min(3, balls), settled(IntakeSide.FRONT, front[balls][0], front[balls][1]));
            assertEquals("back " + balls, Math.min(3, balls), settled(IntakeSide.BACK, back[balls][0], back[balls][1]));
        }
    }

    @Test
    public void emptyIsToldFromTheLightestSingleBall() {
        IntakeCurrentBallEstimator estimator = new IntakeCurrentBallEstimator();
        for (int ms = 0; ms <= 1500; ms += 25) {
            estimator.update(1509, 1436, true, ms);
        }
        assertTrue(estimator.isEmpty());
        for (int ms = 1525; ms <= 3000; ms += 25) {
            estimator.update(2179, 2383, true, ms);
        }
        assertFalse(estimator.isEmpty());
    }

    @Test
    public void startUpSpikeIsSkipped_andStoppingKeepsTheEstimate() {
        IntakeCurrentBallEstimator estimator = new IntakeCurrentBallEstimator();
        estimator.update(5000, 5000, true, 0);
        assertFalse(estimator.isSettled());
        for (int ms = 25; ms <= 1500; ms += 25) {
            estimator.update(2328, 2625, true, ms);
        }
        estimator.update(0, 0, false, 1525);
        assertEquals(1, estimator.getBalls(IntakeSide.FRONT));
    }
}
