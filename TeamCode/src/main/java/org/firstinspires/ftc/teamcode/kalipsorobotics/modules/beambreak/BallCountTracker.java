package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

/**
 * Balls held, from everything that changes it: intaking adds, reversing subtracts (both from the beams, see
 * BeamBreakPairCounter) and shooting takes them off (from the stopper, see BallCountConfig). Pure logic, no
 * hardware: BeamBreakPairReader feeds it, BallCountAction is what OpModes use.
 */
public class BallCountTracker {

    /** Longest gap between reads that still counts as feeding time. */
    private static final double MAX_FEED_GAP_MS = 100;

    private final BeamBreakPairCounter counter = new BeamBreakPairCounter();
    private final StuckBeamCheck frontCheck = new StuckBeamCheck();
    private final StuckBeamCheck backCheck = new StuckBeamCheck();

    private boolean stopperWasOpen = false;
    private double fedMs = 0;
    private double lastTimeMs = Double.NaN;
    private boolean estimated = false;
    private int shots = 0;

    /** One reading, true = blocked. Directions: + intaking, - reversing, 0 stopped. Skip failed reads. Returns the count. */
    public synchronized int update(boolean frontOuter, boolean frontInner, double frontDirection,
                                   boolean backOuter, boolean backInner, double backDirection,
                                   boolean stopperOpen, double timeMs) {
        counter.update(frontOuter, frontInner, frontDirection, backOuter, backInner, backDirection, timeMs);
        frontCheck.update(frontOuter, frontInner);
        backCheck.update(backOuter, backInner);

        double gapMs = Double.isNaN(lastTimeMs) ? 0 : timeMs - lastTimeMs;
        lastTimeMs = timeMs;
        if (stopperWasOpen && (frontDirection > 0 || backDirection > 0)) {
            fedMs += Math.min(gapMs, MAX_FEED_GAP_MS);
        }
        if (stopperWasOpen && !stopperOpen) {
            shotEnded(timeMs);
        }
        stopperWasOpen = stopperOpen;
        return counter.getCount();
    }

    private void shotEnded(double timeMs) {
        double sinceMs = timeMs - BallCountConfig.JUST_ENTERED_MS;
        int before = counter.getCount();
        double shotFedMs = fedMs;
        if (fedMs >= BallCountConfig.FULL_SHOT_MS) {
            counter.resetKeepingEnteredSince(sinceMs);
            estimated = false;
            shots++;
        } else {
            int fired = (int) Math.round(fedMs / BallCountConfig.MS_PER_BALL_SHOT);
            if (fired > 0) {
                counter.remove(fired, sinceMs);
                estimated = true;
                shots++;
            }
        }
        fedMs = 0;
        KLog.d("BeamBreak_BallCount", () -> "event=stopperClosed fedMs=" + Math.round(shotFedMs) + " count=" + before + "->" + counter.getCount()
                + " estimated=" + estimated);
    }

    public synchronized int getCount() {
        return counter.getCount();
    }

    /** Sets what is held now, not counting one in the beams: preload, or a driver correction. */
    public synchronized void setCount(int balls) {
        counter.setCount(Math.max(0, balls));
        estimated = false;
    }

    /** True after a partial shot, until a full shot or setCount: how many were fired is a guess from the feed time. */
    public synchronized boolean isEstimated() {
        return estimated;
    }

    /** False when a beam looks stuck or unplugged. */
    public synchronized boolean isReliable() {
        return !frontCheck.isStuck() && !backCheck.isStuck();
    }

    /** Shots seen so far (full and partial). */
    public synchronized int getShots() {
        return shots;
    }

    synchronized BeamBreakData snapshot(long timestampMs) {
        return counter.snapshot(isReliable(), timestampMs);
    }

    /** A ball always moves both beams, so one that keeps changing alone means the other is dead. */
    private static final class StuckBeamCheck {
        private boolean outer = false;
        private boolean inner = false;
        private int outerAlone = 0;
        private int innerAlone = 0;

        void update(boolean outerNow, boolean innerNow) {
            boolean outerChanged = outerNow != outer;
            boolean innerChanged = innerNow != inner;
            outer = outerNow;
            inner = innerNow;
            if (outerChanged) {
                outerAlone++;
                innerAlone = 0;
            }
            if (innerChanged) {
                innerAlone++;
                outerAlone = 0;
            }
        }

        boolean isStuck() {
            return Math.max(outerAlone, innerAlone) >= BallCountConfig.STUCK_BEAM_CHANGES;
        }
    }
}
