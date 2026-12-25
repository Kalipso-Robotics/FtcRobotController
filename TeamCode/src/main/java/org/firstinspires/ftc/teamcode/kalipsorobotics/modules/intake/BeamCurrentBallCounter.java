package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BeamBreakConfig;

/**
 * Beams and motor current together. The beams count each ball as it passes (BeamBreakBlockCounter), which is quick but can miss
 * one. The current shows how many are held right now (IntakeCurrentBallEstimator), but slowly, and 3 looks like 4. So the beams
 * count, and when the current disagrees for CURRENT_OVERRIDE_MS without a break, the current wins.
 * Can't fix: a mistake between 3 and 4, or anything while the intakes are off.
 */
public class BeamCurrentBallCounter {
    private int count = 0;
    private int lastBlockCount = 0;
    private double lastBlockMs = Double.NEGATIVE_INFINITY;
    private int disagreeingBalls = -1; // what the current says instead, -1 = it agrees
    private double disagreeSinceMs = 0;

    /**
     * Call with every current sample. blockCount = BeamBreakBlockCounter.getTotal(). currentBalls = the estimator's 0 to 3
     * (3 = 3 or more), or -1 when it can't be used: intakes not running inward, stopper open, starting up, or balls from both sides.
     */
    public void update(int blockCount, int currentBalls, double nowMs) {
        if (blockCount != lastBlockCount) {
            count = limit(count + blockCount - lastBlockCount);
            lastBlockCount = blockCount;
            lastBlockMs = nowMs;
        }
        boolean agrees = currentBalls == Math.min(IntakeCurrentBallEstimator.MAX_BALLS, count);
        // Right after a ball the current is still on its way to the new level.
        if (currentBalls < 0 || agrees || nowMs - lastBlockMs < BallCountConfig.CURRENT_AFTER_BALL_MS) {
            disagreeingBalls = -1;
            return;
        }
        if (currentBalls != disagreeingBalls) {
            disagreeingBalls = currentBalls;
            disagreeSinceMs = nowMs;
        }
        if (nowMs - disagreeSinceMs >= BallCountConfig.CURRENT_OVERRIDE_MS) {
            count = currentBalls;
            disagreeingBalls = -1;
        }
    }

    public int getCount() {
        return count;
    }

    /** blockCount = BeamBreakBlockCounter.getTotal() at this moment. */
    public void setCount(int newCount, int blockCount) {
        count = limit(newCount);
        lastBlockCount = blockCount;
        disagreeingBalls = -1;
    }

    private static int limit(int balls) {
        return Math.max(0, Math.min(BeamBreakConfig.CAPACITY, balls));
    }
}
