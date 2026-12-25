package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;

/**
 * Balls held, from both intake motors' current: balls = offset + a * front amps + b * back amps. Needs both intakes running
 * inward against the closed stopper. One formula per side the balls came in from, since they load the motors differently.
 * 3 means 3 or more: the 4th ball does not change either current. Fit on one run (2026-12-24), see BallCountConfig.
 */
public class IntakeCurrentBallEstimator {
    public static final int MAX_BALLS = 3;

    private double startMs = Double.NaN; // NaN = not running
    private double frontMA = Double.NaN;
    private double backMA = Double.NaN;
    private boolean isSettled = false;

    /** Call with every new current sample. running = both intakes powered inward. Stopped: keeps the last estimate. */
    public void update(double newFrontMA, double newBackMA, boolean running, double nowMs) {
        if (!running) {
            startMs = Double.NaN;
            return;
        }
        if (Double.isNaN(startMs)) {
            startMs = nowMs;
        }
        if (nowMs - startMs < BallCountConfig.CURRENT_IGNORE_MS) {
            frontMA = newFrontMA; // the start-up spike looks like balls
            backMA = newBackMA;
            isSettled = false;
            return;
        }
        frontMA += BallCountConfig.CURRENT_FILTER * (newFrontMA - frontMA);
        backMA += BallCountConfig.CURRENT_FILTER * (newBackMA - backMA);
        isSettled = true;
    }

    /** False until the motors have run past their start-up spike once. */
    public boolean isSettled() {
        return isSettled;
    }

    /** Nothing held. Both formulas have to agree, so it works whichever sides the balls came in from. */
    public boolean isEmpty() {
        return isSettled && getBalls(IntakeSide.FRONT) == 0 && getBalls(IntakeSide.BACK) == 0;
    }

    /** 0 to 3, 3 = 3 or more. from = the side all the balls came in from. */
    public int getBalls(IntakeSide from) {
        double[] fit = from == IntakeSide.FRONT ? BallCountConfig.CURRENT_FIT_FROM_FRONT : BallCountConfig.CURRENT_FIT_FROM_BACK;
        double balls = fit[0] + fit[1] * frontMA / 1000 + fit[2] * backMA / 1000;
        return (int) Math.max(0, Math.min(MAX_BALLS, Math.round(balls)));
    }
}
