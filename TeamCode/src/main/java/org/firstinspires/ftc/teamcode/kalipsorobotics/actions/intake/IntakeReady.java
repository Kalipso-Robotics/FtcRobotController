package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

/**
 * Watches whether the shot's feed reached its speed: done once IntakeRun reports either side within
 * IntakeConfig.FEED_RPS_TOLERANCE of its target RPS, or after FEED_GATE_TIMEOUT_MS with timedOut() = true (logged).
 * ShootAllAction does not wait for it: the intake starts first, and the stopper opens IntakeConfig.SHOT_PRE_FEED_MS later.
 * IntakeRun does the spinning; this only checks it.
 */
public class IntakeReady extends Action {
    public static final String TAG = "Shooting_IntakeReady";

    private final IntakeRun intakeRun;
    private final ElapsedTime timer = new ElapsedTime();
    private boolean timedOut = false;

    public IntakeReady(IntakeRun intakeRun) {
        this.intakeRun = intakeRun;
    }

    public boolean timedOut() {
        return timedOut;
    }

    public IntakeRun getIntakeRun() {
        return intakeRun;
    }

    @Override
    protected void update() {
        if (isDone) {
            return;
        }
        if (!hasStarted) {
            hasStarted = true;
            timer.reset();
            KLog.d(TAG, () -> "event=start targetRps=" + intakeRun.getTargetRPS() + " tolRps=" + IntakeConfig.FEED_RPS_TOLERANCE);
        }

        if (intakeRun.isWithinRange()) {
            isDone = true;
            KLog.d(TAG, () -> String.format("event=ready waitMs=%.0f targetRps=%.2f",
                    timer.milliseconds(), intakeRun.getTargetRPS()));
        } else if (timer.milliseconds() >= IntakeConfig.FEED_GATE_TIMEOUT_MS) {
            isDone = true;
            timedOut = true;
            KLog.e(TAG, String.format("event=timeout waitMs=%.0f targetRps=%.2f", timer.milliseconds(), intakeRun.getTargetRPS()));
        } else {
            KLog.d(TAG, "event=waiting reason=rpsOutOfRange");
        }
    }
}
