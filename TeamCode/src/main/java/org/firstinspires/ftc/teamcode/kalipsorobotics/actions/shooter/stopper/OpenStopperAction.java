package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.stopper;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KActionSet;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

/**
 * Opens the stopper and is done IntakeConfig.STOPPER_OPEN_MS later (KServo's own estimate, ~160 ms, is slower).
 * Auto: {@code new OpenStopperAction(stopper)}
 * Pattern source: CloseStopperAction (its mirror).
 */
public class OpenStopperAction extends KActionSet {
    public static final String TAG = "Shooting_Stopper";

    private final ElapsedTime openTimer = new ElapsedTime();

    public OpenStopperAction(Stopper stopper) {
        KLog.d(TAG, () -> "event=start open");
        KServoAutoAction openStopper = new KServoAutoAction(stopper.getStopper(), ModuleConfig.STOPPER_SERVO_OPEN_POS);
        openStopper.setName("openStopper");
        this.addAction(openStopper);
    }

    // KActionSet never sets hasStarted; callers (ShootAllAction.getOpenStopper().getHasStarted() in the data
    // collectors) use it as "the feed has begun", so set it the first loop this set runs.
    @Override
    public void update() {
        if (!hasStarted) {
            openTimer.reset();
        }
        super.update();
        hasStarted = true;
        if (!isDone && openTimer.milliseconds() >= IntakeConfig.STOPPER_OPEN_MS) {
            setIsDone(true);
        }
    }

    /** Only the timer ends it, not KServo's estimate, so STOPPER_OPEN_MS can also be longer than the estimate. */
    @Override
    protected boolean isUpdateDone() {
        return isDone;
    }
}
