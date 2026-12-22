package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.ActionResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction.Cell;

/**
 * Waits on vision, moves nothing (pattern: ShooterReady). The camera must already point at lookCell (the turret
 * follows the Cell on the robot's end, SharedData.getTargetPoint()); while this runs it tells vision so
 * (SharedData.startHiveLook), which lets vision read "frames but no tags" as "lookCell is down".
 *
 * Three modes:
 *   - untilKnown(lookCell, ms): done as soon as vision knows which Cell is up: the Hive is tipping (vision already
 *     says where the swing ends), or vision gave an answer after this started. For a check: decide and go at once,
 *     wait out a swing later (untilSettled) where the robot ends up.
 *   - untilSettled(lookCell, ms): done once the Hive is not tipping AND vision gave an answer after this started.
 *     Before a shot, so it never shoots into a swinging Cell.
 *   - untilUp(cell, ms): done once that Cell is up and the Hive is not tipping. For trip 0: wait for the partner to
 *     tip Cell A so Cell B is up.
 * "An answer after this started" matters: without it a wait would end on the first loop, before vision has looked.
 * Every mode gives up after the timeout (timedOut() = true) and the auto carries on with whatever
 * SharedData.getHiveUpCell() says, which is always vision's best answer.
 */
public class CheckHiveStateAction extends Action {
    public static final String TAG = "Vision_WaitForHive";

    private enum Mode { KNOWN, SETTLED, UP }

    private final Mode mode;
    private final Cell lookCell;
    private final double timeoutMS;
    private final ElapsedTime actionTime = new ElapsedTime();
    private long startNanos;
    private boolean timedOut = false;
    private boolean knownEndsOnTip = true;
    private double lastLogMs = -1e9;
    private double delayMS = 0;                            // wait this long before checking (0 = check at once)
    private final ElapsedTime delayTime = new ElapsedTime();
    private boolean delayStarted = false;

    private CheckHiveStateAction(Mode mode, Cell lookCell, double timeoutMS) {
        this.mode = mode;
        this.lookCell = lookCell;
        this.timeoutMS = timeoutMS;
    }

    /** Done when the Hive is tipping or vision has a fresh answer, or after timeoutMS. */
    public static CheckHiveStateAction untilKnown(Cell lookCell, double timeoutMS) {
        return new CheckHiveStateAction(Mode.KNOWN, lookCell, timeoutMS);
    }

    /** Done when the Hive is not tipping and vision has a fresh answer, or after timeoutMS. */
    public static CheckHiveStateAction untilSettled(Cell lookCell, double timeoutMS) {
        return new CheckHiveStateAction(Mode.SETTLED, lookCell, timeoutMS);
    }

    public static CheckHiveStateAction untilSettled(Cell lookCell) {
        return untilSettled(lookCell, AprilTagConfig.HIVE_WAIT_TIMEOUT_MS);
    }

    /** Done when this Cell is up and the Hive is not tipping, or after timeoutMS. Looks at that Cell. */
    public static CheckHiveStateAction untilUp(Cell cell, double timeoutMS) {
        return new CheckHiveStateAction(Mode.UP, cell, timeoutMS);
    }

    public static CheckHiveStateAction untilUp(Cell cell) {
        return untilUp(cell, AprilTagConfig.HIVE_WAIT_TIMEOUT_MS);
    }

    /**
     * untilKnown only: true (default) = a seen tip ends the wait at once; false = only a fresh reading (tags seen, or
     * no tags during the look) ends it, so a short false "tipping" blip can't decide the check on its own.
     */
    public CheckHiveStateAction setKnownEndsOnTip(boolean endsOnTip) {
        this.knownEndsOnTip = endsOnTip;
        return this;
    }

    /**
     * Waits delayMS before it starts checking: no look, no answers count, and the timeout only starts after it.
     * Default 0 (checks at once).
     */
    public CheckHiveStateAction setDelayMS(double delayMS) {
        this.delayMS = delayMS;
        return this;
    }

    public boolean timedOut() {
        return timedOut;
    }

    @Override
    protected void update() {
        if (isDone) return;

        // Delay: do nothing until it is over.
        if (!delayStarted) {
            delayStarted = true;
            delayTime.reset();
        }
        if (delayTime.milliseconds() < delayMS) {
            return;
        }

        if (!hasStarted) {
            hasStarted = true;
            actionTime.reset();
            startNanos = System.nanoTime();
            SharedData.startHiveLook(lookCell);
            KLog.d(TAG, () -> "name=" + getName() + " event=start mode=" + mode + " look=" + lookCell
                    + " upCell=" + SharedData.getHiveUpCell() + " source=" + SharedData.getHiveUpCellSource()
                    + " tipping=" + SharedData.isHiveTipping());
        }

        boolean tipping = SharedData.isHiveTipping();
        boolean freshAnswer = SharedData.getHiveReadingNanos() > startNanos;
        boolean ready;
        switch (mode) {
            case KNOWN:
                ready = (knownEndsOnTip && tipping) || freshAnswer;
                break;
            case SETTLED:
                ready = !tipping && freshAnswer;
                break;
            default: // UP
                ready = !tipping && SharedData.getHiveUpCell() == lookCell;
                break;
        }

        double elapsedMs = actionTime.milliseconds();
        if (elapsedMs - lastLogMs >= 200) { // what the wait sees, ~5 times a second
            lastLogMs = elapsedMs;
            KLog.d(TAG, () -> "name=" + getName() + " event=waiting mode=" + mode + " look=" + lookCell
                    + " upCell=" + SharedData.getHiveUpCell() + " source=" + SharedData.getHiveUpCellSource()
                    + " tipping=" + tipping + " freshAnswer=" + freshAnswer
                    + " frameAgeMs=" + Math.round(SharedData.getHiveCameraFrameAgeMs())
                    + " elapsedMs=" + Math.round(elapsedMs));
        }

        if (ready) {
            finish(freshAnswer ? "ready" : "readyOnTip");
        } else if (actionTime.milliseconds() > timeoutMS) { // not when it just became ready: that is not a timeout
            timedOut = true;
            finish("timeout");
        }
    }

    private void finish(String event) {
        actionResult = new ActionResult<>(SharedData.getHiveUpCell());
        isDone = true;
        SharedData.stopHiveLook();
        KLog.d(TAG, () -> "name=" + getName() + " event=" + event + " mode=" + mode + " look=" + lookCell
                + " upCell=" + SharedData.getHiveUpCell() + " source=" + SharedData.getHiveUpCellSource()
                + " tipping=" + SharedData.isHiveTipping() + " elapsedMs=" + Math.round(actionTime.milliseconds()));
    }
}
