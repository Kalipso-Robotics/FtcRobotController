package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.beambreak;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

/**
 * Runs both intakes in until enough balls are held, or in reverse until few enough are left, then stops them. Needs a
 * running BallCountAction. Without a fresh, reliable count it just runs until the timeout, so a dead sensor turns it
 * into a timed intake instead of stopping early.
 *
 * <pre>
 *   auto.addAction(IntakeToBallCountAction.intakeUntil(intake, 3, 4000));
 *   setLastIntakeAction(IntakeToBallCountAction.ejectDownTo(intake, 0, 1500));
 * </pre>
 */
public class IntakeToBallCountAction extends Action {
    public static final String TAG = "Intaking_IntakeToBallCount";

    private final Intake intake;
    private final boolean eject;
    private final int targetCount;
    private final double timeoutMs;
    private final ElapsedTime timer = new ElapsedTime();
    private double reachedAtMs = -1;
    private boolean timedOut = false;

    public static IntakeToBallCountAction intakeUntil(Intake intake, int count, double timeoutMs) {
        return new IntakeToBallCountAction(intake, false, count, timeoutMs);
    }

    public static IntakeToBallCountAction intakeUntilFull(Intake intake, double timeoutMs) {
        return intakeUntil(intake, SharedData.getBeamBreakData().getCapacity(), timeoutMs);
    }

    public static IntakeToBallCountAction ejectDownTo(Intake intake, int countLeft, double timeoutMs) {
        return new IntakeToBallCountAction(intake, true, countLeft, timeoutMs);
    }

    private IntakeToBallCountAction(Intake intake, boolean eject, int targetCount, double timeoutMs) {
        this.intake = intake;
        this.eject = eject;
        this.targetCount = targetCount;
        this.timeoutMs = timeoutMs;
        this.name = (eject ? "ejectDownTo_" : "intakeUntil_") + targetCount;
    }

    @Override
    protected void update() {
        if (isDone) {
            return;
        }
        if (!hasStarted) {
            hasStarted = true;
            timer.reset();
        }
        double nowMs = timer.milliseconds();
        BeamBreakData data = SharedData.getBeamBreakData();
        boolean trusted = data.isFresh(WaitForBallCountAction.MAX_DATA_AGE_MS) && data.isReliable();
        boolean reached = trusted && (eject ? data.getCount() <= targetCount : data.getCount() >= targetCount);
        if (!reached) {
            reachedAtMs = -1;
        } else if (reachedAtMs < 0) {
            reachedAtMs = nowMs;
        }

        // Partial eject stops at once, or the next one leaves too.
        double runOnMs = !eject ? BallCountConfig.INTAKE_RUN_ON_MS : targetCount == 0 ? BallCountConfig.EJECT_RUN_ON_MS : 0;
        timedOut = !reached && nowMs >= timeoutMs;
        if (timedOut || (reached && nowMs - reachedAtMs >= runOnMs)) {
            KLog.d(TAG, () -> "name=" + getName() + " event=done count=" + data.getCount() + " timedOut=" + timedOut + " trusted=" + trusted);
            setIsDone(true);
            return;
        }
        intake.run(eject ? -1 : IntakeConfig.intakePower);
    }

    /** Finishing or cancelling both stop the intakes, if this action was running them. */
    @Override
    public void setIsDone(boolean isDone) {
        if (isDone && !this.isDone && hasStarted) {
            intake.stop();
        }
        super.setIsDone(isDone);
    }

    /** Done because time ran out, not because the count was reached. */
    public boolean isTimedOut() {
        return timedOut;
    }
}
