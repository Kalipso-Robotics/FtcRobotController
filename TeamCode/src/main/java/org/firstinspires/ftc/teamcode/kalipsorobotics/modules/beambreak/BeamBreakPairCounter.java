package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BeamBreakConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;

/**
 * Counts the balls held from two beam breaks per intake (V2 robot: one pair in each intake's side walls), by treating
 * each pair like a quadrature encoder. No hardware in here. BallCountTracker adds the shots.
 *
 * <pre>
 *   outer inner    a ball going in steps down this list, one coming back out steps up it
 *     .     .      0  clear
 *     X     .      1  arriving
 *     X     X      2  in both beams (counted from here)
 *     .     X      3  leaving the outer beam
 *     .     .      4  = one ball in
 * </pre>
 *
 * One beam flickering through one of the ball's holes steps forward and straight back, so it cancels by itself. Both
 * looking clear for a moment does not, so a clear shorter than BallCountConfig.CLEAR_FLICKER_MS is undone
 * afterwards. That is not a debounce: nothing is delayed. Debouncing made every case worse (balls cross at ~2.5 m/s).
 * It must see (nearly) every step, so it has to be fed every ~2-5 ms, not once per main loop.
 *
 * Works best with the beams about 13 mm apart where touching balls leave both of them clear.
 */
public class BeamBreakPairCounter {

    private static final int STEPS_PER_BALL = 4;

    /** Not reading for this long (ms) means a step against the motor was really three steps with it. */
    private static final double BLIND_GAP_MS = 25;

    /** One intake's pair of beams. */
    private static final class Side {
        private int steps = 0;
        private int lastPhase = 0;
        private int lastStep = 1;
        private double phaseSinceMs = Double.NEGATIVE_INFINITY;

        // where we were before the current phase, to go back to if that phase turns out to be a flicker
        private int stepsBefore = 0;
        private int phaseBefore = 0;
        private int lastStepBefore = 1;

        void update(boolean outer, boolean inner, int motorDirection, double timeMs, double gapMs) {
            int phase = outer ? (inner ? 2 : 1) : (inner ? 3 : 0);
            if (phase == lastPhase) {
                return;
            }
            boolean wasFlicker = lastPhase == 0 && timeMs - phaseSinceMs < BallCountConfig.CLEAR_FLICKER_MS;
            if (wasFlicker) { // both beams looked clear for a moment: judge it as one jump from the phase before
                int change = change(phaseBefore, phase, motorDirection, lastStepBefore, 0);
                steps = stepsBefore + change;
                lastStep = change == 0 ? lastStepBefore : Integer.signum(change);
            } else {
                stepsBefore = steps;
                phaseBefore = lastPhase;
                lastStepBefore = lastStep;
                int change = change(lastPhase, phase, motorDirection, lastStep, gapMs);
                steps += change;
                lastStep = Integer.signum(change);
            }
            phaseSinceMs = wasFlicker && phase == phaseBefore ? Double.NEGATIVE_INFINITY : timeMs;
            lastPhase = phase;
        }

        private static int change(int from, int to, int motorDirection, int lastStep, double gapMs) {
            int change = (to - from) & 3;
            if (change == 2) { // a step was missed between two reads: it went the way the intake is turning
                return 2 * (motorDirection != 0 ? motorDirection : lastStep);
            }
            if (gapMs >= BLIND_GAP_MS && change == 3 && motorDirection > 0) {
                return 3;
            }
            if (gapMs >= BLIND_GAP_MS && change == 1 && motorDirection < 0) {
                return -3;
            }
            return change == 3 ? -1 : change;
        }

        /** Net balls in; negative when more left through this side than came in (it entered from the other one). */
        int net() {
            return Math.floorDiv(steps + STEPS_PER_BALL - 2, STEPS_PER_BALL);
        }

        /** Forget the balls that are past the beams, keep one that is in them right now. */
        void reset() {
            steps = lastPhase;
            stepsBefore = phaseBefore == 3 ? -1 : phaseBefore; // reset during a flicker: still keep the balls in the beams
        }

        void add(int extraSteps) {
            steps += extraSteps;
            stepsBefore += extraSteps;
        }
    }

    private final Side front = new Side();
    private final Side back = new Side();
    private int floorCorrection = 0;
    private int count = 0;
    private double lastTimeMs = Double.NaN;
    private final double[] enteredAtMs = new double[16]; // when each of the newest ball came in, oldest first
    private int entered = 0;

    /**
     * One reading of all four beams, true = blocked. Directions: + intaking, - reversing, 0 stopped (only used when a
     * step was missed). timeMs: when it was read, from any steadily running clock. Skip failed reads, don't pass them.
     */
    public synchronized int update(boolean frontOuter, boolean frontInner, double frontDirection,
                                   boolean backOuter, boolean backInner, double backDirection, double timeMs) {
        double gapMs = Double.isNaN(lastTimeMs) ? 0 : timeMs - lastTimeMs;
        lastTimeMs = timeMs;
        front.update(frontOuter, frontInner, (int) Math.signum(frontDirection), timeMs, gapMs);
        back.update(backOuter, backInner, (int) Math.signum(backDirection), timeMs, gapMs);
        int before = count;
        recount();
        for (int i = before; i < count; i++) {
            if (entered == enteredAtMs.length) {
                System.arraycopy(enteredAtMs, 1, enteredAtMs, 0, --entered);
            }
            enteredAtMs[entered++] = timeMs;
        }
        entered = Math.max(0, entered - Math.max(0, before - count)); // the newest one goes back out first
        return count;
    }

    /** Everything past the beams is gone. A ball in the beams right now stays counted. */
    public synchronized void reset() {
        front.reset();
        back.reset();
        floorCorrection = 0;
        entered = 0;
        recount();
    }

    /** After a full shot: like reset(), but balls that came in after sinceMs can't have been fired yet, so they stay. */
    synchronized void resetKeepingEnteredSince(double sinceMs) {
        int keep = enteredSince(sinceMs);
        reset();
        front.add(STEPS_PER_BALL * Math.max(0, keep - count));
        recount();
    }

    /** After a partial shot: takes off up to this many, never the ones that came in after sinceMs. */
    synchronized void remove(int balls, double sinceMs) {
        front.add(-STEPS_PER_BALL * Math.max(0, Math.min(balls, count - enteredSince(sinceMs))));
        recount();
    }

    private int enteredSince(double sinceMs) {
        int n = 0;
        while (n < entered && enteredAtMs[entered - 1 - n] > sinceMs) {
            n++;
        }
        return Math.min(n, count);
    }

    /** Sets the count of balls past the beams, e.g. the preload at the start of an auto. */
    public synchronized void setCount(int ballsPastBeams) {
        reset();
        front.add(STEPS_PER_BALL * ballsPastBeams);
        recount();
    }

    /** Balls held. Not capped at the capacity, so an extra balls shows up. */
    public synchronized int getCount() {
        return count;
    }

    private void recount() {
        int net = front.net() + back.net();
        floorCorrection = Math.max(floorCorrection, -net); // below zero is impossible: an entry was missed earlier
        count = net + floorCorrection;
    }

    /** The snapshot SharedData serves. Positions, A end to B end: front outer, front inner, back inner, back outer. */
    synchronized BeamBreakData snapshot(boolean reliable, long timestampMs) {
        int mask = (front.lastPhase == 1 || front.lastPhase == 2 ? 1 : 0) | (front.lastPhase >= 2 ? 2 : 0)
                | (back.lastPhase >= 2 ? 4 : 0) | (back.lastPhase == 1 || back.lastPhase == 2 ? 8 : 0);
        return new BeamBreakData(count, count, BeamBreakConfig.CAPACITY, 4, mask, mask, 0, true, mask != 0, reliable, timestampMs);
    }
}
