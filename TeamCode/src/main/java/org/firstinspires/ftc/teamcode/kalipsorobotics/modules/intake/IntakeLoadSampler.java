package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakBlockCounter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.Locale;

/**
 * Feeds both intake motors' speed to the ball counter: held balls load the rollers and slow them down. The speed comes with the
 * main loop's bulk read, so it costs nothing. Current shows the same load, but every reading is an extra hub command that
 * slows the beam reads, so it is only logged (BallCountConfig.LOG_CURRENT), and only while no ball is passing.
 */
public class IntakeLoadSampler {
    private static final double SAMPLE_MS = 25;
    private static final double FULL_POWER = 0.95; // the speeds are only known at power 1
    /** An intake motor slower than this at full power is stalled, and heats up quickly. */
    private static final double STALLED_RPS = 1;
    private static final double STALL_WARNING_MS = 1000;

    private static final double CURRENT_HOLD_MS = 800;
    private static final double CURRENT_AFTER_BALL_MS = 600;

    private final BeamBreakBlockCounter counter;
    private double lastSampleMs = Double.NEGATIVE_INFINITY;
    private double startMs = Double.NaN; // NaN = not intaking
    private double notStalledMs = 0;
    private double stalledMs = 0;
    private double steadyFrontRPS = Double.NaN; // both at SPEED_VOLTAGE
    private double steadyBackRPS = Double.NaN;
    private boolean sampleFront = false;
    private double frontMA = 0;
    private double backMA = 0;

    public IntakeLoadSampler(BeamBreakBlockCounter counter) {
        this.counter = counter;
    }

    /** Call every loop, after the bulk cache was cleared and SharedData.refreshVoltage. Returns true when it took a sample. nowMs = System.nanoTime() / 1e6. */
    public boolean sample(Intake intake, boolean isStopperClosed, double nowMs) {
        IntakeModule front = intake.getModule(IntakeSide.FRONT);
        IntakeModule back = intake.getModule(IntakeSide.BACK);
        boolean isIntaking = front.getPower() >= FULL_POWER && back.getPower() >= FULL_POWER;
        boolean isOff = front.getPower() == 0 && back.getPower() == 0;
        if (!isIntaking) {
            startMs = Double.NaN;
            stalledMs = 0;
        }
        if (isOff || nowMs - lastSampleMs < SAMPLE_MS) {
            if (isOff) {
                counter.updateMotors(0, 0, false, SharedData.getVoltage(), nowMs);
            }
            return false;
        }
        lastSampleMs = nowMs;
        double frontRPS = front.getRPS();
        double backRPS = back.getRPS();
        counter.updateMotors(frontRPS, backRPS, isIntaking && isStopperClosed, SharedData.getVoltage(), nowMs);
        if (isIntaking) {
            if (Double.isNaN(startMs)) {
                startMs = nowMs;
                notStalledMs = nowMs;
                steadyFrontRPS = Double.NaN;
                steadyBackRPS = Double.NaN;
            }
            if (nowMs - startMs >= BallCountConfig.SPEED_IGNORE_MS) {
                double voltageScale = BeamBreakBlockCounter.voltageScale(SharedData.getVoltage());
                steadyFrontRPS = smooth(steadyFrontRPS, frontRPS * voltageScale);
                steadyBackRPS = smooth(steadyBackRPS, backRPS * voltageScale);
            }
            if (frontRPS > STALLED_RPS && backRPS > STALLED_RPS) {
                notStalledMs = nowMs;
            }
            stalledMs = nowMs - notStalledMs;
        }
        if (BallCountConfig.LOG_CURRENT && isSteady(CURRENT_HOLD_MS, CURRENT_AFTER_BALL_MS, nowMs)) {
            sampleFront = !sampleFront; // one side per sample
            if (sampleFront) {
                frontMA = front.getCurrentMA();
            } else {
                backMA = back.getCurrentMA();
            }
        }
        return true;
    }

    /** Intaking at full power for holdMs, and no beam saw a ball for afterBallMs. */
    public boolean isSteady(double holdMs, double afterBallMs, double nowMs) {
        return nowMs - startMs >= holdMs && nowMs - counter.getLastBallMs() >= afterBallMs; // false while startMs is NaN
    }

    private static double smooth(double old, double now) {
        return Double.isNaN(old) ? now : old + 0.15 * (now - old);
    }

    /** The last hold ran an EMPTY robot: takes its speed as the empty speed. False when it was too short. */
    public boolean calibrateEmpty() {
        if (Double.isNaN(steadyFrontRPS)) {
            return false;
        }
        counter.setEmptySpeed(steadyFrontRPS, steadyBackRPS);
        return true;
    }

    /** An intake has not turned for a while at full power: let go. */
    public boolean isStalled() {
        return stalledMs > STALL_WARNING_MS;
    }

    /** One log line, on the clock of the beam lines. mA: old values until the speed is steady (see LOG_CURRENT), and only one side is new on each line. */
    public String toLogLine(Intake intake) {
        IntakeModule front = intake.getModule(IntakeSide.FRONT);
        IntakeModule back = intake.getModule(IntakeSide.BACK);
        return String.format(Locale.US, "event=motor t=%.1f frontMA=%.0f backMA=%.0f frontRPS=%.2f backRPS=%.2f frontPower=%.2f backPower=%.2f combined=%d sure=%.2f volts=%.2f",
                lastSampleMs, frontMA, backMA, front.getRPS(), back.getRPS(), front.getPower(), back.getPower(),
                counter.getCount(), counter.getConfidence(), SharedData.getVoltage());
    }
}
