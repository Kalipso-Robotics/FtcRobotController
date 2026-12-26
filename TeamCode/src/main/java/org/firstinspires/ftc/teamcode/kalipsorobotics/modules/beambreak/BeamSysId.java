package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * SysId for the beam breaks: from trials where the real number of balls is known, picks the settings BeamBreakBlockCounter
 * needs on each side, and says which beam sits in a bad place. Pure logic, no hardware. The BeamSysId OpMode records the trials.
 */
public class BeamSysId {

    // The merge times tried: 0, 0.5, 1 ... 60 ms. Longer ones only won by merging a parked ball's flicker, and would merge real balls too.
    private static final double MERGE_STEP_MS = 0.5;
    private static final int MERGE_STEPS = 121;
    private static final int[] BEAM_CHOICES = {3, 1, 2}; // the first one wins a tie
    /** Kept above the longest clear seen inside a ball when no trial shows how close two balls can get. */
    private static final double OPEN_END_MARGIN_MS = 20;
    private static final int RIGHT_SCORE = 100_000; // above any sum of errors, so more trials right always wins

    // When to warn. Judgement calls: enough data that one odd ball does not set them off.
    private static final int MIN_BALLS = 4;
    private static final int MIN_SWAP_TRIALS = 2;
    private static final double CLEAR_MAJORITY = 0.75;
    private static final double MAX_MISSED = 0.2;
    private static final int MIN_FLICKER_CHANGES = 2; // blocked and clear again; one change can be a parked ball leaving
    private static final double MIN_READS_PER_BALL = 2;

    private static final int ALL_BEAMS = 15;
    private static final int FRONT_BEAMS = 3;
    private static final int BACK_BEAMS = 12;

    /** One line of BeamBreakPairReader.logBeams(). */
    public static final class Event {
        private static final Pattern LINE = Pattern.compile(
                "(?:^|\\s)t=(-?\\d+(?:\\.\\d+)?) gap=(-?\\d+(?:\\.\\d+)?) m=(\\d+) f=(-?\\d) b=(-?\\d)(?:\\s|$)");

        final double timeMs;
        final double gapMs; // since the previous read
        final int mask; // 1 front outer, 2 front inner, 4 back outer, 8 back inner
        final int frontDirection;
        final int backDirection;

        Event(double timeMs, double gapMs, int mask, int frontDirection, int backDirection) {
            this.timeMs = timeMs;
            this.gapMs = gapMs;
            this.mask = mask;
            this.frontDirection = frontDirection;
            this.backDirection = backDirection;
        }

        /** null when the line is not a beam line (event=..., other log lines). */
        public static Event parse(String line) {
            Matcher m = LINE.matcher(line);
            if (!m.find()) {
                return null;
            }
            return new Event(Double.parseDouble(m.group(1)), Double.parseDouble(m.group(2)), Integer.parseInt(m.group(3)),
                    Integer.parseInt(m.group(4)), Integer.parseInt(m.group(5)));
        }
    }

    /** One hold of the intake with a known result. The first event is the state at the start of the hold. */
    public static final class Trial {
        final int front; // balls that really came in there; -1 = a trial with balls going out
        final int back;
        final int out; // balls that really went out, whichever side; 0 for a trial with balls coming in
        final List<Event> events;

        private Trial(int front, int back, int out, List<Event> events) {
            this.front = front;
            this.back = back;
            this.out = out;
            this.events = new ArrayList<>(events);
        }

        public static Trial in(int front, int back, List<Event> events) {
            return new Trial(front, back, 0, events);
        }

        public static Trial out(int balls, List<Event> events) {
            return new Trial(-1, -1, balls, events);
        }
    }

    /** What to use on one side, and how well it did. */
    public static final class SideFit {
        public int beams = 3; // see BeamBreakBlockCounter.isBlocked()
        public double mergeInMs;
        public double mergeLowMs; // every merge time from low to high does equally well
        public double mergeHighMs;
        public int right; // trials counted exactly
        public int trials;
        public int rightLeftOut; // same, each trial judged by a fit that never saw it: the honest score
    }

    public static final class Result {
        public final SideFit front = new SideFit();
        public final SideFit back = new SideFit();
        public double mergeOutMs;
        public int outRight;
        public int outTrials;
        /** Wiring, placement and read speed problems, worst first, each one a full sentence that says what to do. */
        public final List<String> warnings = new ArrayList<>();

        /** The lines to paste into BallCountConfig. */
        public List<String> toConfigLines() {
            return Arrays.asList(
                    String.format(Locale.US, "public static double BLOCK_MERGE_IN_FRONT_MS = %.1f;", front.mergeInMs),
                    String.format(Locale.US, "public static double BLOCK_MERGE_IN_BACK_MS = %.1f;", back.mergeInMs),
                    String.format(Locale.US, "public static double BLOCK_MERGE_OUT_MS = %.1f;", mergeOutMs),
                    String.format(Locale.US, "public static int BLOCK_BEAMS_FRONT = %d;", front.beams),
                    String.format(Locale.US, "public static int BLOCK_BEAMS_BACK = %d;", back.beams));
        }

        /** Uses the result right away, until the app restarts. */
        public void apply() {
            BallCountConfig.BLOCK_MERGE_IN_FRONT_MS = front.mergeInMs;
            BallCountConfig.BLOCK_MERGE_IN_BACK_MS = back.mergeInMs;
            BallCountConfig.BLOCK_MERGE_OUT_MS = mergeOutMs;
            BallCountConfig.BLOCK_BEAMS_FRONT = front.beams;
            BallCountConfig.BLOCK_BEAMS_BACK = back.beams;
        }
    }

    /** Works with any number of trials, also none. A side without trials keeps the current BallCountConfig values. */
    public static Result fit(List<Trial> trials) {
        List<Trial> in = new ArrayList<>();
        List<Trial> out = new ArrayList<>();
        for (Trial trial : trials) {
            (trial.front < 0 ? out : in).add(trial);
        }
        Result result = new Result();
        fitSide(result.front, in, true, BallCountConfig.BLOCK_BEAMS_FRONT, BallCountConfig.BLOCK_MERGE_IN_FRONT_MS);
        fitSide(result.back, in, false, BallCountConfig.BLOCK_BEAMS_BACK, BallCountConfig.BLOCK_MERGE_IN_BACK_MS);
        fitOut(result, out);
        addWarnings(result.warnings, trials, in);
        return result;
    }

    // ---- Fit

    /** A setting that does best, and the merge times around it that do equally well. */
    private static final class Choice {
        int beamIndex;
        double mergeMs;
        double lowMs;
        double highMs;

        int cell() {
            int step = (int) Math.round(mergeMs / MERGE_STEP_MS);
            return beamIndex * MERGE_STEPS + Math.max(0, Math.min(MERGE_STEPS - 1, step));
        }
    }

    private static void fitSide(SideFit fit, List<Trial> trials, boolean isFront, int configBeams, double configMergeMs) {
        int[][] scores = new int[trials.size()][BEAM_CHOICES.length * MERGE_STEPS]; // [trial][beam choice and merge time]
        int[] total = new int[BEAM_CHOICES.length * MERGE_STEPS];
        boolean[] hasBalls = new boolean[trials.size()]; // the others only catch crosstalk: too easy for the score
        for (int t = 0; t < scores.length; t++) {
            Trial trial = trials.get(t);
            int truth = isFront ? trial.front : trial.back;
            hasBalls[t] = truth > 0;
            fit.trials += hasBalls[t] ? 1 : 0;
            for (int cell = 0; cell < total.length; cell++) {
                int counted = netBallsIn(trial, isFront, BEAM_CHOICES[cell / MERGE_STEPS],
                        cell % MERGE_STEPS * MERGE_STEP_MS, BallCountConfig.BLOCK_MERGE_OUT_MS);
                scores[t][cell] = score(counted, truth);
                total[cell] += scores[t][cell];
            }
        }

        Choice config = new Choice();
        config.beamIndex = configBeams == 1 ? 1 : configBeams == 2 ? 2 : 0;
        config.mergeMs = config.lowMs = config.highMs = configMergeMs;
        Choice best = fit.trials > 0 ? choose(total, configMergeMs) : config;
        fit.beams = BEAM_CHOICES[best.beamIndex];
        fit.mergeInMs = best.mergeMs;
        fit.mergeLowMs = best.lowMs;
        fit.mergeHighMs = best.highMs;
        for (int t = 0; t < scores.length; t++) {
            if (hasBalls[t]) {
                int[] others = new int[total.length];
                for (int cell = 0; cell < others.length; cell++) {
                    others[cell] = total[cell] - scores[t][cell];
                }
                Choice unseen = fit.trials > 1 ? choose(others, configMergeMs) : config;
                fit.right += scores[t][best.cell()] > 0 ? 1 : 0;
                fit.rightLeftOut += scores[t][unseen.cell()] > 0 ? 1 : 0;
            }
        }
    }

    private static void fitOut(Result result, List<Trial> trials) {
        int[][] scores = new int[trials.size()][MERGE_STEPS];
        int[] total = new int[MERGE_STEPS];
        for (int t = 0; t < scores.length; t++) {
            Trial trial = trials.get(t);
            for (int step = 0; step < MERGE_STEPS; step++) {
                double mergeMs = step * MERGE_STEP_MS;
                int counted = -netBallsIn(trial, true, result.front.beams, result.front.mergeInMs, mergeMs)
                        - netBallsIn(trial, false, result.back.beams, result.back.mergeInMs, mergeMs);
                scores[t][step] = score(counted, trial.out);
                total[step] += scores[t][step];
            }
        }
        result.outTrials = trials.size();
        result.mergeOutMs = BallCountConfig.BLOCK_MERGE_OUT_MS;
        if (!trials.isEmpty()) {
            Choice best = choose(total, BallCountConfig.BLOCK_MERGE_OUT_MS);
            result.mergeOutMs = best.mergeMs;
            for (int[] trialScores : scores) {
                result.outRight += trialScores[best.cell()] > 0 ? 1 : 0;
            }
        }
    }

    /** What the robot's counter makes of one side of a trial. */
    private static int netBallsIn(Trial trial, boolean isFront, int beams, double mergeInMs, double mergeOutMs) {
        BeamBreakBlockCounter.Side side = new BeamBreakBlockCounter.Side();
        int balls = 0;
        boolean isFirst = true;
        for (Event event : trial.events) {
            int mask = isFront ? event.mask : event.mask >> 2;
            boolean blocked = BeamBreakBlockCounter.isBlocked((mask & 1) != 0, (mask & 2) != 0, beams);
            if (isFirst && blocked) {
                side.startBlocked();
            }
            isFirst = false;
            balls += side.update(blocked, isFront ? event.frontDirection : event.backDirection, event.timeMs, mergeInMs, mergeOutMs);
        }
        return balls;
    }

    private static int score(int counted, int truth) {
        return counted == truth ? RIGHT_SCORE : -Math.abs(counted - truth);
    }

    /** The highest score, then the first beam choice, then the middle of the widest run of merge times. */
    private static Choice choose(int[] score, double configMergeMs) {
        int best = 0;
        for (int cell = 1; cell < score.length; cell++) {
            best = score[cell] > score[best] ? cell : best;
        }

        Choice choice = new Choice();
        choice.beamIndex = best / MERGE_STEPS;
        int firstCell = choice.beamIndex * MERGE_STEPS;
        int low = 0;
        int high = -1;
        int runStart = 0;
        for (int step = 0; step < MERGE_STEPS; step++) {
            if (score[firstCell + step] != score[best]) {
                runStart = step + 1;
            } else if (step - runStart > high - low) {
                low = runStart;
                high = step;
            }
        }
        choice.lowMs = low * MERGE_STEP_MS;
        choice.highMs = high * MERGE_STEP_MS;
        choice.mergeMs = (low + high) / 2 * MERGE_STEP_MS;
        if (high == MERGE_STEPS - 1) { // no balls close together in the trials, so the middle means nothing
            boolean isConfigGood = configMergeMs >= choice.lowMs && configMergeMs <= choice.highMs;
            choice.mergeMs = isConfigGood ? configMergeMs : Math.min(choice.mergeMs, choice.lowMs + OPEN_END_MARGIN_MS);
        }
        return choice;
    }

    // ---- Warnings. Beams are bits, as in Event.mask.

    private static void addWarnings(List<String> warnings, List<Trial> all, List<Trial> in) {
        int wrong = addEmptyTrialWarnings(warnings, in); // beams with a bigger problem than their place
        wrong |= addWiringWarnings(warnings, all, in, wrong);
        addSingleBallWarnings(warnings, in, true, wrong);
        addSingleBallWarnings(warnings, in, false, wrong);
        addReadSpeedWarning(warnings, all, in);
    }

    /** Returns the beams that are blocked without a ball. */
    private static int addEmptyTrialWarnings(List<String> warnings, List<Trial> in) {
        int stuck = 0;
        int flickering = 0;
        for (Trial trial : in) {
            if (trial.front != 0 || trial.back != 0 || trial.events.isEmpty()) {
                continue;
            }
            int alwaysBlocked = ALL_BEAMS;
            for (Event event : trial.events) {
                alwaysBlocked &= event.mask;
            }
            stuck |= alwaysBlocked;
            for (int beam = 1; beam < ALL_BEAMS; beam <<= 1) {
                flickering |= changes(trial, beam) >= MIN_FLICKER_CHANGES ? beam : 0;
            }
        }
        if (stuck == ALL_BEAMS) {
            warnings.add("All four beams read blocked with no ball in the robot. Flip BLOCKED_IS_LOW in BallCountConfig.");
        } else if (stuck != 0) {
            warnings.add(names(stuck) + " read blocked with no ball there. Take out any parked ball, then aim the sensor at its partner and clean it.");
        }
        if (flickering != 0) {
            warnings.add(names(flickering) + " flickered with no ball there. Tighten the sensor mount and check the plug and the aim.");
        }
        return stuck;
    }

    /** Returns the beams whose name or cable looks wrong. */
    private static int addWiringWarnings(List<String> warnings, List<Trial> all, List<Trial> in, int stuck) {
        int swappedTrials = 0;
        int normalTrials = 0;
        int frontBalls = 0;
        int backBalls = 0;
        for (Trial trial : in) {
            frontBalls += trial.front;
            backBalls += trial.back;
            if (trial.front > 0 == trial.back > 0) {
                continue;
            }
            int ownBeams = trial.front > 0 ? FRONT_BEAMS : BACK_BEAMS;
            if (changes(trial, ownBeams) > 0) {
                normalTrials++;
            } else if (changes(trial, ALL_BEAMS & ~ownBeams) > 0) {
                swappedTrials++;
            }
        }
        if (swappedTrials >= MIN_SWAP_TRIALS && swappedTrials >= CLEAR_MAJORITY * (swappedTrials + normalTrials)) {
            warnings.add(String.format(Locale.US, "In %d of %d trials the balls only changed the beams of the other side. Swap the front and back names in the robot configuration: %s with %s, and %s with %s.",
                    swappedTrials, swappedTrials + normalTrials, names(1), names(4), names(2), names(8)));
            return ALL_BEAMS;
        }

        int dead = 0;
        for (int beam = 1; beam < ALL_BEAMS; beam <<= 1) {
            int changes = 0;
            for (Trial trial : all) {
                changes += changes(trial, beam);
            }
            boolean hadBalls = ((beam & FRONT_BEAMS) != 0 ? frontBalls : backBalls) >= MIN_BALLS;
            dead |= changes == 0 && hadBalls && (beam & stuck) == 0 ? beam : 0;
        }
        if (dead != 0) {
            warnings.add(names(dead) + " never changed, although balls went past. Check the plug, the port and the name in the robot configuration.");
        }
        return dead;
    }

    /** Order and placement, from the trials with one ball: only there it is clear which ball a beam saw. */
    private static void addSingleBallWarnings(List<String> warnings, List<Trial> in, boolean isFront, int wrongBeams) {
        int outer = isFront ? 1 : 4;
        int inner = isFront ? 2 : 8;
        int balls = 0;
        int missedOuter = 0;
        int missedInner = 0;
        int missedBoth = 0;
        int ordered = 0;
        int innerFirst = 0;
        for (Trial trial : in) {
            if (!isSingleBall(trial, isFront)) {
                continue;
            }
            balls++;
            double outerMs = firstBlockedMs(trial, outer);
            double innerMs = firstBlockedMs(trial, inner);
            missedOuter += Double.isNaN(outerMs) ? 1 : 0;
            missedInner += Double.isNaN(innerMs) ? 1 : 0;
            missedBoth += Double.isNaN(outerMs) && Double.isNaN(innerMs) ? 1 : 0;
            ordered += outerMs < innerMs || innerMs < outerMs ? 1 : 0; // false when one is NaN
            innerFirst += innerMs < outerMs ? 1 : 0;
        }
        if (ordered >= MIN_BALLS && innerFirst >= CLEAR_MAJORITY * ordered) {
            warnings.add(String.format(Locale.US, "%s was blocked before %s in %d of %d balls. Their names look swapped: swap them in the robot configuration.",
                    names(inner), names(outer), innerFirst, ordered));
        }
        if (balls < MIN_BALLS || (wrongBeams & (outer | inner)) == (outer | inner)) {
            return;
        }
        if (missedBoth > 0) {
            warnings.add(String.format(Locale.US, "%d of %d balls blocked neither %s nor %s. No setting can fix this: move the sensors to where every ball passes.",
                    missedBoth, balls, names(outer), names(inner)));
        }
        addMissedWarning(warnings, outer & ~wrongBeams, missedOuter, balls);
        addMissedWarning(warnings, inner & ~wrongBeams, missedInner, balls);
    }

    private static void addMissedWarning(List<String> warnings, int beam, int missed, int balls) {
        if (beam != 0 && missed >= MAX_MISSED * balls) {
            warnings.add(String.format(Locale.US, "%s missed %d of %d balls. %s", names(beam), missed, balls,
                    missed == balls ? "Check its name and port in the robot configuration, then its height."
                            : "Move it nearer the middle of the ball path."));
        }
    }

    private static void addReadSpeedWarning(List<String> warnings, List<Trial> all, List<Trial> in) {
        List<Double> gaps = new ArrayList<>();
        for (Trial trial : all) {
            for (Event event : trial.events) {
                gaps.add(event.gapMs);
            }
        }
        List<Double> blocks = new ArrayList<>();
        for (Trial trial : in) {
            for (int beam = 1; beam < ALL_BEAMS; beam <<= 1) {
                double longestMs = isSingleBall(trial, (beam & FRONT_BEAMS) != 0) ? longestBlockMs(trial, beam) : 0;
                if (longestMs > 0) {
                    blocks.add(longestMs);
                }
            }
        }
        if (blocks.size() < MIN_BALLS) {
            return;
        }
        double blockMs = median(blocks);
        double gapMs = median(gaps);
        if (blockMs < MIN_READS_PER_BALL * gapMs) {
            warnings.add(String.format(Locale.US, "A ball blocks a beam for about %.0f ms, but the beams are only read every %.0f ms, so balls can slip between two reads. Lower READ_PERIOD_MS, do less on that hub, or run the intake slower.",
                    blockMs, gapMs));
        }
    }

    /** One ball on this side, none on the other. Not when a ball sits in the beams at the start (an older one) or end (not past them yet). */
    private static boolean isSingleBall(Trial trial, boolean isFront) {
        if (trial.front != (isFront ? 1 : 0) || trial.back != (isFront ? 0 : 1) || trial.events.isEmpty()) {
            return false;
        }
        int parked = trial.events.get(0).mask | trial.events.get(trial.events.size() - 1).mask;
        return (parked & (isFront ? FRONT_BEAMS : BACK_BEAMS)) == 0;
    }

    /** How often any of these beams changed. */
    private static int changes(Trial trial, int beams) {
        int changes = 0;
        for (int i = 1; i < trial.events.size(); i++) {
            changes += Integer.bitCount((trial.events.get(i).mask ^ trial.events.get(i - 1).mask) & beams);
        }
        return changes;
    }

    /** NaN = never blocked. */
    private static double firstBlockedMs(Trial trial, int beam) {
        for (Event event : trial.events) {
            if ((event.mask & beam) != 0) {
                return event.timeMs;
            }
        }
        return Double.NaN;
    }

    /** 0 = never blocked, or never clear again. */
    private static double longestBlockMs(Trial trial, int beam) {
        double longestMs = 0;
        double sinceMs = Double.NaN;
        for (Event event : trial.events) {
            boolean blocked = (event.mask & beam) != 0;
            if (blocked && Double.isNaN(sinceMs)) {
                sinceMs = event.timeMs;
            } else if (!blocked && !Double.isNaN(sinceMs)) {
                longestMs = Math.max(longestMs, event.timeMs - sinceMs);
                sinceMs = Double.NaN;
            }
        }
        return longestMs;
    }

    private static double median(List<Double> values) {
        Collections.sort(values);
        int middle = values.size() / 2;
        return values.size() % 2 == 1 ? values.get(middle) : (values.get(middle - 1) + values.get(middle)) / 2;
    }

    /** Names in the robot configuration. DEVICE_NAMES has the back inner beam before the back outer one, the mask does not. */
    private static String names(int beams) {
        int[] nameIndex = {0, 1, 3, 2};
        StringBuilder names = new StringBuilder();
        for (int bit = 0; bit < nameIndex.length; bit++) {
            if ((beams & 1 << bit) != 0) {
                names.append(names.length() > 0 ? " and " : "").append(BallCountConfig.DEVICE_NAMES[nameIndex[bit]]);
            }
        }
        return names.toString();
    }
}
