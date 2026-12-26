package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BeamBreakConfig;

/**
 * Balls held, as a Bayes filter: a probability for each count, moved by every piece of evidence. getCount() is the likeliest one.
 * <pre>
 *   a ball passes a beam          moves everything one up or down; the beams miss some balls
 *   both intake motors' speed     one clue about how many are held right now, 4 turn like 3 (updateMotors)
 *   a ball parked in a beam       outer beam = full, inner beam = about 3 (Parked)
 *   reversing with clear beams    empty
 * </pre>
 * One ball = one block: either beam of a side blocked, with short clears inside a ball ignored. The intake direction says in or
 * out, not the order of the beams: on the robot half the balls blocked only one beam, or both in the wrong order. Shots are not
 * counted here. Tuning: BallCountConfig, from BeamSysId logs. BeamSysId fits the beams and merge times through the same Side class.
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
                // Intake stopped: a held ball rolling back into the beam, not a new one.
                if (power != 0 && (isNewBall || isTurnedAround)) {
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

    /**
     * A ball that stays in a beam: the balls before it leave no more room. Outer beam while intaking = full. Inner beam = at least
     * PARKED_INNER_BALLS, also when the ball rolls back into it after the stop, but not when the intake stopped with a ball halfway.
     */
    private static final class Parked {
        private double outerMs = 0; // up while blocked, down while clear: a jammed ball flickers
        private double innerMs = 0;
        private boolean wasInner = false;
        private boolean rolledBack = false;

        /** On the way to PARKED_OUTER_MS. */
        boolean isStopping() {
            return outerMs > 0.6 * BallCountConfig.PARKED_OUTER_MS;
        }

        /** At least this many balls are in the robot. */
        int update(boolean outer, boolean inner, double power, double stepMs) {
            outerMs = power > 0 ? Math.max(0, Math.min(BallCountConfig.PARKED_OUTER_MS, outerMs + (outer ? stepMs : -stepMs))) : 0;
            if (!inner || power < 0) {
                innerMs = 0;
                rolledBack = false;
            } else {
                rolledBack = wasInner ? rolledBack : power == 0;
                innerMs += wasInner && (power > 0 || rolledBack) ? stepMs : 0;
            }
            wasInner = inner && power >= 0;
            if (outerMs >= BallCountConfig.PARKED_OUTER_MS) {
                return BeamBreakConfig.CAPACITY;
            }
            return innerMs >= BallCountConfig.PARKED_INNER_MS ? PARKED_INNER_BALLS : 0;
        }
    }

    /** Touching balls: a side that stays blocked longer than one ball can. */
    private static final class Length {
        private double startMs = 0;
        private boolean isDone = true;

        /** True once per block. */
        boolean isTwoBalls(int change, boolean blocked, double power, boolean isParked, double oneBallMs, double timeMs) {
            if (change > 0) {
                startMs = timeMs;
                isDone = false;
            }
            isDone |= power <= 0 || isParked; // a ball at rest is not a long one
            if (isDone || !blocked || timeMs - startMs <= oneBallMs) {
                return false;
            }
            isDone = true;
            return true;
        }
    }

    private static final int PARKED_INNER_BALLS = 3;
    private static final int COUNTS = BeamBreakConfig.CAPACITY + 1;
    // How likely the evidence is with 0, 1, 2, 3, 4 balls held.
    private static final double[] PARKED_OUTER = {0.002, 0.002, 0.002, 0.03, 1};
    private static final double[] PARKED_INNER = {0.003, 0.01, 0.03, 1, 0.8};
    /** No count is ever impossible, or no later evidence could bring it back. */
    private static final double MIN_CHANCE = 0.001;
    private static final double SPEED_FILTER = 0.15; // per sample (25 ms)
    // The empty speed is also learned (belts, rollers), but only near the known one: one ball can be only 1.2 RPS slower.
    private static final double EMPTY_SURE = 0.9;
    private static final double EMPTY_MAX_CHANGE_RPS = 1;
    private static final double EMPTY_FILTER = 0.01;

    // At SPEED_VOLTAGE, so it holds for any battery. Kept between OpModes. NaN = BallCountConfig's.
    private static double emptyFrontRPS = Double.NaN;
    private static double emptyBackRPS = Double.NaN;

    private final Side front = new Side();
    private final Side back = new Side();
    private double[] beamChance = new double[COUNTS]; // of holding this many without the speed clue of right now, adds up to 1
    private double[] chance = beamChance; // with it
    private int count = 0; // the likeliest
    private int frontTotal = 0;
    private int backTotal = 0;
    private double lastMs = Double.NaN;
    private final Parked frontParked = new Parked();
    private final Parked backParked = new Parked();
    private final Length frontLength = new Length();
    private final Length backLength = new Length();
    private boolean wasInnerParked = false;
    private double lastBallMs = Double.NEGATIVE_INFINITY;
    private double motorStartMs = Double.NaN; // NaN = not intaking
    private double[] speedLikelihood = null; // the speed clue of right now, null = none
    private double frontDropNow = Double.NaN; // RPS slower than empty, smoothed
    private double backDropNow = Double.NaN;
    private double voltageScale = 1; // above 1 = weaker battery than SPEED_VOLTAGE
    private double reverseMs = 0;
    private double clearMs = 0;

    public BeamBreakBlockCounter() {
        setCount(0);
    }

    /** beams: 1 = outer only, 2 = inner only, 3 = either one. */
    static boolean isBlocked(boolean outer, boolean inner, int beams) {
        return outer && (beams & 1) != 0 || inner && (beams & 2) != 0;
    }

    /** One reading. Powers: + intaking, - reversing. timeMs = System.nanoTime() / 1e6. */
    public synchronized void update(boolean frontOuter, boolean frontInner, double frontPower,
                                    boolean backOuter, boolean backInner, double backPower, double timeMs) {
        boolean frontBlocked = isBlocked(frontOuter, frontInner, BallCountConfig.BLOCK_BEAMS_FRONT);
        boolean backBlocked = isBlocked(backOuter, backInner, BallCountConfig.BLOCK_BEAMS_BACK);
        int frontChange = front.update(frontBlocked, frontPower, timeMs, BallCountConfig.BLOCK_MERGE_IN_FRONT_MS, BallCountConfig.BLOCK_MERGE_OUT_MS);
        int backChange = back.update(backBlocked, backPower, timeMs, BallCountConfig.BLOCK_MERGE_IN_BACK_MS, BallCountConfig.BLOCK_MERGE_OUT_MS);
        frontTotal += frontChange;
        backTotal += backChange;
        addBeamBall(frontChange, timeMs);
        addBeamBall(backChange, timeMs);

        double stepMs = Double.isNaN(lastMs) ? 0 : timeMs - lastMs;
        lastMs = timeMs;
        int frontAtLeast = frontParked.update(frontOuter, frontInner, frontPower, stepMs);
        int backAtLeast = backParked.update(backOuter, backInner, backPower, stepMs);
        int atLeast = Math.max(frontAtLeast, backAtLeast);
        if (atLeast == BeamBreakConfig.CAPACITY) {
            weigh(PARKED_OUTER);
        } else if (atLeast == PARKED_INNER_BALLS && !wasInnerParked) {
            weigh(PARKED_INNER); // once per ball: the same ball is not new evidence on every read
        }
        wasInnerParked = atLeast == PARKED_INNER_BALLS;
        double oneBallMs = BallCountConfig.BLOCK_ONE_BALL_MS * Math.max(1, voltageScale); // slower rollers, slower balls
        if (frontLength.isTwoBalls(frontChange, frontBlocked, frontPower, frontParked.isStopping(), oneBallMs, timeMs)
                | backLength.isTwoBalls(backChange, backBlocked, backPower, backParked.isStopping(), oneBallMs, timeMs)) {
            keepSpeedClue();
            addBall(1 - BallCountConfig.CHANCE_LONG_IS_TWO, 0);
            lastBallMs = timeMs;
        }

        boolean isReversing = frontPower < 0 && backPower < 0;
        reverseMs = isReversing ? reverseMs + stepMs : 0;
        clearMs = isReversing && !frontBlocked && !backBlocked ? clearMs + stepMs : 0;
        if (reverseMs >= BallCountConfig.BLOCK_EMPTY_REVERSE_MS && clearMs >= BallCountConfig.BLOCK_EMPTY_CLEAR_MS) {
            setCount(0);
        }
    }

    /** change: +1 = a beam saw a ball come in, -1 = go out. */
    private void addBeamBall(int change, double timeMs) {
        if (change == 0) {
            return;
        }
        lastBallMs = timeMs;
        keepSpeedClue();
        if (change > 0) {
            addBall(BallCountConfig.CHANCE_FALSE_BALL, BallCountConfig.CHANCE_TWO_BALLS);
            return;
        }
        double[] next = new double[COUNTS];
        for (int balls = 0; balls < COUNTS; balls++) {
            next[Math.max(0, balls - 1)] += beamChance[balls] * (1 - BallCountConfig.CHANCE_FALSE_OUT);
            next[balls] += beamChance[balls] * BallCountConfig.CHANCE_FALSE_OUT;
        }
        setChance(next);
    }

    /** One ball came in, or none or two with these chances. */
    private void addBall(double chanceNone, double chanceTwo) {
        double[] next = new double[COUNTS];
        for (int balls = 0; balls < COUNTS; balls++) {
            next[balls] += beamChance[balls] * chanceNone;
            next[Math.min(COUNTS - 1, balls + 1)] += beamChance[balls] * (1 - chanceNone - chanceTwo);
            next[Math.min(COUNTS - 1, balls + 2)] += beamChance[balls] * chanceTwo;
        }
        setChance(next);
    }

    /** Bayes: chance times how likely this evidence is with that many balls. */
    private void weigh(double[] likelihood) {
        double[] next = new double[COUNTS];
        for (int balls = 0; balls < COUNTS; balls++) {
            next[balls] = beamChance[balls] * likelihood[balls];
        }
        setChance(next);
    }

    private void setChance(double[] next) {
        beamChance = normalize(next);
        updateCount();
    }

    private static double[] normalize(double[] values) {
        double sum = 0;
        for (double value : values) {
            sum += value;
        }
        double[] result = new double[COUNTS];
        for (int balls = 0; balls < COUNTS; balls++) {
            result[balls] = MIN_CHANCE + (1 - COUNTS * MIN_CHANCE) * values[balls] / sum;
        }
        return result;
    }

    /** Puts the speed clue on top of the beams. A ball no beam saw is only considered here, where the speed can confirm it. */
    private void updateCount() {
        chance = beamChance;
        if (speedLikelihood != null) {
            double[] next = new double[COUNTS];
            double missed = 0; // chance of one more than the beams saw, two more, ...
            for (int balls = 0; balls < COUNTS; balls++) {
                double held = beamChance[balls] * (1 - BallCountConfig.CHANCE_MISSED_BALL) + missed;
                missed = held * BallCountConfig.CHANCE_MISSED_BALL;
                next[balls] = held * speedLikelihood[balls];
            }
            chance = normalize(next);
        }
        count = 0;
        for (int balls = 1; balls < COUNTS; balls++) {
            count = chance[balls] > chance[count] ? balls : count;
        }
    }

    /** The load is about to change: what the speed said until now stays, and the next steady speed is a new clue. */
    private void keepSpeedClue() {
        beamChance = chance;
        dropSpeedClue();
    }

    private void dropSpeedClue() {
        speedLikelihood = null;
        frontDropNow = Double.NaN;
        backDropNow = Double.NaN;
    }

    /**
     * Both intake motors' speed, every 25 ms or so. isIntaking = both at full power inward against a closed stopper, else the
     * speed says nothing. However long it lasts, a steady speed is one clue: its error (another day, other balls) is the same in
     * every sample, so adding the samples up would let a slightly wrong table outvote the beams.
     * volts = battery now. The empty speed goes up and down with it; what a ball takes off is its load, the same on any battery.
     */
    public synchronized void updateMotors(double frontRPS, double backRPS, boolean isIntaking, double volts, double timeMs) {
        voltageScale = voltageScale(volts);
        if (!isIntaking) {
            motorStartMs = Double.NaN; // the last clue stays until the next ball
            return;
        }
        if (Double.isNaN(motorStartMs)) {
            motorStartMs = timeMs;
            frontDropNow = Double.NaN;
            backDropNow = Double.NaN;
        }
        if (timeMs - motorStartMs < BallCountConfig.SPEED_IGNORE_MS || timeMs - lastBallMs < BallCountConfig.SPEED_AFTER_BALL_MS) {
            return;
        }
        if (Double.isNaN(emptyFrontRPS)) {
            setEmptySpeed(BallCountConfig.EMPTY_FRONT_RPS, BallCountConfig.EMPTY_BACK_RPS);
        }
        // How much slower than empty, as if at SPEED_VOLTAGE when empty: the drop itself is not scaled.
        double frontDrop = emptyFrontRPS / voltageScale - frontRPS;
        double backDrop = emptyBackRPS / voltageScale - backRPS;
        frontDropNow = smooth(frontDropNow, frontDrop);
        backDropNow = smooth(backDropNow, backDrop);
        double[] likelihood = new double[COUNTS];
        for (int balls = 0; balls < COUNTS; balls++) {
            likelihood[balls] = Math.exp(-Math.min(BallCountConfig.SPEED_MAX_TRUST, speedError(balls)));
        }
        speedLikelihood = likelihood;
        updateCount();
        // Only when both the beams and the speed say empty.
        if (chance[0] > EMPTY_SURE && Math.abs(frontDrop) < EMPTY_MAX_CHANGE_RPS && Math.abs(backDrop) < EMPTY_MAX_CHANGE_RPS) {
            setEmptySpeed(emptyFrontRPS - EMPTY_FILTER * frontDrop * voltageScale, emptyBackRPS - EMPTY_FILTER * backDrop * voltageScale);
        }
    }

    /** Times a speed = that speed at SPEED_VOLTAGE. 1 when no voltage has been read yet. */
    public static double voltageScale(double volts) {
        return volts > 0 ? Math.pow(BallCountConfig.SPEED_VOLTAGE / volts, BallCountConfig.SPEED_VOLTAGE_EXPONENT) : 1;
    }

    private static double smooth(double old, double now) {
        return Double.isNaN(old) ? now : old + SPEED_FILTER * (now - old);
    }

    /** How badly this count fits the speed now: the distance to the nearest speed measured with it. */
    private double speedError(int balls) {
        double smallest = Double.POSITIVE_INFINITY;
        for (double[] drop : BallCountConfig.SPEED_DROPS[Math.min(balls, BallCountConfig.SPEED_DROPS.length - 1)]) {
            // A motor can't lose more than all of its speed.
            double front = (frontDropNow - Math.min(drop[0], emptyFrontRPS / voltageScale)) / BallCountConfig.SPEED_SPREAD_RPS;
            double back = (backDropNow - Math.min(drop[1], emptyBackRPS / voltageScale)) / BallCountConfig.SPEED_SPREAD_RPS;
            smallest = Math.min(smallest, (front * front + back * back) / 2);
        }
        return smallest;
    }

    /** What both motors turn at full power with an empty robot, at SPEED_VOLTAGE. */
    public synchronized void setEmptySpeed(double frontRPS, double backRPS) {
        emptyFrontRPS = frontRPS;
        emptyBackRPS = backRPS;
    }

    /** When a beam last counted a ball, in or out. */
    public synchronized double getLastBallMs() {
        return lastBallMs;
    }

    /** 0 to 1: the chance that getCount() is right, by this filter's own numbers. */
    public synchronized double getConfidence() {
        return chance[count];
    }

    public synchronized int getCount() {
        return count;
    }

    /** Balls in minus balls out through the front since the start. A ball in the front and out the back is +1 here, -1 there. */
    public synchronized int getFrontTotal() {
        return frontTotal;
    }

    public synchronized int getBackTotal() {
        return backTotal;
    }

    /** A count you know. */
    public synchronized void setCount(int count) {
        double[] next = new double[COUNTS];
        next[Math.max(0, Math.min(COUNTS - 1, count))] = 1;
        dropSpeedClue(); // it was about the balls before
        setChance(next);
    }
}
