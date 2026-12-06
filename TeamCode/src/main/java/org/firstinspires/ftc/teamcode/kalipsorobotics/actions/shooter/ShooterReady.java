package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig.SHOOTER_READY_TIMEOUT_MS;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import com.qualcomm.robotcore.util.ElapsedTime;

public class ShooterReady extends Action {
    public static final String TAG = "Shooting_ShooterReady";

    ShooterRun shooterRun;
    ElapsedTime actionTime;
    private double timeoutMS;
    private boolean timedOut = false;

    public ShooterReady(ShooterRun shooterRun) {
        this.shooterRun = shooterRun;
        this.actionTime = new ElapsedTime();
        this.timeoutMS = SHOOTER_READY_TIMEOUT_MS;
    }


    public boolean timedOut() {
        return timedOut;
    }


    @Override
    protected void update() {
        if (isDone) {
            KLog.d(TAG, () -> "name=" + getName() + " event=skip reason=alreadyDone");
            return;
        }

        if (!hasStarted) {
            actionTime.reset();
            hasStarted = true;
        }

        double currentRPS = shooterRun.getShooter().getRPS();
        double targetRPS = shooterRun.getTargetRPS();

        boolean isWithinRange = shooterRun.isWithinRange();
        KLog.d(TAG, () -> "name=" + getName() + " withinRange=" + isWithinRange + " shooterRunDone=" + shooterRun.getIsDone());
        if (isWithinRange) {
            isDone = true;

            KLog.d(TAG, () -> "name=" + getName() + " event=READY_WITHIN_RANGE distanceMm=" + shooterRun.getDistanceMM()
                    + " deltaRps=" + (targetRPS - currentRPS) + " rps=" + currentRPS + " targetRps=" + targetRPS
                    + " elapsedMs=" + actionTime.milliseconds());
        } else {
            KLog.d(TAG, () -> "name=" + getName() + " event=waiting reason=rpsOutOfRange");
        }

        // Not when it just became ready: that is not a timeout.
        if (!isDone && actionTime.milliseconds() > timeoutMS) {
            KLog.d(TAG, () -> "name=" + getName() + " event=READY_TTIMEOUT distanceMm=" + shooterRun.getDistanceMM()
                    + " deltaRps=" + (targetRPS - currentRPS) + " rps=" + currentRPS + " targetRps=" + targetRPS
                    + " elapsedMs=" + actionTime.milliseconds());
            timedOut = true;
            isDone = true;
        }

    }

    public ShooterRun getShooterRun() {
        return shooterRun;
    }

    public void setTimeOutMs(double ms) {
        this.timeoutMS = ms;
    }
}
