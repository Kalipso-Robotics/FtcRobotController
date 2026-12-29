package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Done once the turret is aligned. Leaves TurretAutoAlign running (stop() now switches it to STOP mode,
 * and callers keep aiming through the shot). ShootAllAction skips it for SOTM shots.
 */
public class TurretReady extends Action {
    public static final String TAG = "Shooting_TurretReady";
    private static final double TURRET_TIMEOUT_MS = 3000; // TODO-measure

    private final TurretAutoAlign turretAutoAlign;
    private double timeoutMS;
    private final ElapsedTime timer = new ElapsedTime();
    private boolean timedOut = false;

    /** Done when aligned, or after 3 s regardless (setTimeOutMs changes it; TeleOp uses TurretConfig.TELEOP_READY_TIMEOUT_MS). */
    public TurretReady(TurretAutoAlign turretAutoAlign) {
        this.turretAutoAlign = turretAutoAlign;
        this.timeoutMS = TURRET_TIMEOUT_MS;
    }

    public void setTimeOutMs(double ms) {
        this.timeoutMS = ms;
    }

    public boolean timedOut() {
        return timedOut;
    }

    @Override
    protected void update() {
        if (isDone) {
            return;
        }

        if (!hasStarted) {
            timer.reset();
            hasStarted = true;
            KLog.d(TAG, () -> "event=start name=" + getName());
        }

        if (turretAutoAlign.isWithinRange()) {
            isDone = true;
            KLog.d(TAG, () -> String.format("event=done name=%s timeMs=%.0f targetDeg=%.1f",
                    getName(), timer.milliseconds(), Math.toDegrees(turretAutoAlign.getTargetAngleRad())));
            return;
        }

        if (!timedOut && timer.milliseconds() > timeoutMS) {
            timedOut = true;
            isDone = true;
            KLog.d(TAG, () -> String.format("event=timeout name=%s timeMs=%.0f deltaDeg=%.1f",
                    getName(), timer.milliseconds(), turretAutoAlign.getDeltaAngleDeg()));
        }
    }
}
