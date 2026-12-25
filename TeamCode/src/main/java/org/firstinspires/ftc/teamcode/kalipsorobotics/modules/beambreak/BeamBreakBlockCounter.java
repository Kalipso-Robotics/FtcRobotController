package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;

/**
 * One ball = one block: either beam of a side blocked, with short clears inside a ball ignored. The intake direction says in or
 * out, not the order of the beams: on the robot half the balls blocked only one beam, or both in the wrong order, and
 * BeamBreakPairCounter missed those (BallCountTest, 2026-12-24). Shots are not counted here.
 * BeamSysId fits the beams to use and the merge times per side, by replaying logs through the same Side class.
 */
public class BeamBreakBlockCounter {

    static final class Side {
        private boolean isBlocked = false;
        private int direction = 1; // last way the intake turned
        private int countedDirection = 0; // direction of the last counted block
        private double clearSinceMs = Double.NEGATIVE_INFINITY;

        /** A ball already in the beam that was counted on its way in. */
        void startBlocked() {
            isBlocked = true;
            countedDirection = 1;
        }

        /** +1 = a ball in, -1 = a ball out, 0 = nothing new. */
        int update(boolean blocked, double power, double timeMs, double mergeInMs, double mergeOutMs) {
            if (power != 0) {
                direction = power > 0 ? 1 : -1;
            }
            int change = 0;
            if (blocked) {
                double mergeMs = direction > 0 ? mergeInMs : mergeOutMs;
                boolean isNewBall = !isBlocked && timeMs - clearSinceMs > mergeMs;
                boolean isTurnedAround = direction != countedDirection; // e.g. stopped in the beam, then reversed out
                if (isNewBall || isTurnedAround) {
                    change = direction;
                    countedDirection = direction;
                }
            } else if (isBlocked) {
                clearSinceMs = timeMs;
            }
            isBlocked = blocked;
            return change;
        }
    }

    private final Side front = new Side();
    private final Side back = new Side();
    private int count = 0;
    private int frontTotal = 0;
    private int backTotal = 0;

    /** beams: 1 = outer only, 2 = inner only, 3 = either one. */
    static boolean isBlocked(boolean outer, boolean inner, int beams) {
        return outer && (beams & 1) != 0 || inner && (beams & 2) != 0;
    }

    /** One reading. Blocked = see isBlocked(), with the beams BallCountConfig picks for that side. Powers: + intaking, - reversing. */
    public synchronized void update(boolean frontBlocked, double frontPower, boolean backBlocked, double backPower, double timeMs) {
        int frontChange = front.update(frontBlocked, frontPower, timeMs, BallCountConfig.BLOCK_MERGE_IN_FRONT_MS, BallCountConfig.BLOCK_MERGE_OUT_MS);
        int backChange = back.update(backBlocked, backPower, timeMs, BallCountConfig.BLOCK_MERGE_IN_BACK_MS, BallCountConfig.BLOCK_MERGE_OUT_MS);
        frontTotal += frontChange;
        backTotal += backChange;
        count = Math.max(0, count + frontChange + backChange);
    }

    public synchronized int getCount() {
        return count;
    }

    /** Every ball in minus every ball out since the start, may be below 0 when balls in were missed. For BeamCurrentBallCounter. */
    public synchronized int getTotal() {
        return frontTotal + backTotal;
    }

    /** Balls in minus balls out through the front since the start. A ball in the front and out the back is +1 here, -1 there. */
    public synchronized int getFrontTotal() {
        return frontTotal;
    }

    public synchronized int getBackTotal() {
        return backTotal;
    }

    public synchronized void setCount(int count) {
        this.count = Math.max(0, count);
    }
}
