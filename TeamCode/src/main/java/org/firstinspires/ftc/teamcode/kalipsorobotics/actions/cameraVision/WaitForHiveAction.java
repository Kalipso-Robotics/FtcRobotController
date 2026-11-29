package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.HiveTagLocalizer.Cell;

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
public class WaitForHiveAction extends Action {
    public static final String TAG = "Vision_WaitForHive";

    private enum Mode { KNOWN, SETTLED, UP }

    private final Mode mode;
    private final Cell lookCell;
    private final double timeoutMS;
    private final ElapsedTime actionTime = new ElapsedTime();
    private long startNanos;
    private boolean timedOut = false;

    private WaitForHiveAction(Mode mode, Cell lookCell, double timeoutMS) {
        this.mode = mode;
        this.lookCell = lookCell;
        this.timeoutMS = timeoutMS;
    }

    /** Done when the Hive is tipping or vision has a fresh answer, or after timeoutMS. */
    public static WaitForHiveAction untilKnown(Cell lookCell, double timeoutMS) {
        return new WaitForHiveAction(Mode.KNOWN, lookCell, timeoutMS);
    }

    /** Done when the Hive is not tipping and vision has a fresh answer, or after timeoutMS. */
    public static WaitForHiveAction untilSettled(Cell lookCell, double timeoutMS) {
        return new WaitForHiveAction(Mode.SETTLED, lookCell, timeoutMS);
    }

    public static WaitForHiveAction untilSettled(Cell lookCell) {
        return untilSettled(lookCell, AprilTagConfig.HIVE_WAIT_TIMEOUT_MS);
    }

    /** Done when this Cell is up and the Hive is not tipping, or after timeoutMS. Looks at that Cell. */
    public static WaitForHiveAction untilUp(Cell cell, double timeoutMS) {
        return new WaitForHiveAction(Mode.UP, cell, timeoutMS);
    }

    public static WaitForHiveAction untilUp(Cell cell) {
        return untilUp(cell, AprilTagConfig.HIVE_WAIT_TIMEOUT_MS);
    }

    public boolean timedOut() {
        return timedOut;
    }

    @Override
    protected void update() {
        if (isDone) return;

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
                ready = tipping || freshAnswer;
                break;
            case SETTLED:
                ready = !tipping && freshAnswer;
                break;
            default: // UP
                ready = !tipping && SharedData.getHiveUpCell() == lookCell;
                break;
        }

        if (ready) {
            finish("ready");
        } else if (actionTime.milliseconds() > timeoutMS) { // not when it just became ready: that is not a timeout
            timedOut = true;
            finish("timeout");
        }
    }

    private void finish(String event) {
        isDone = true;
        SharedData.stopHiveLook();
        KLog.d(TAG, () -> "name=" + getName() + " event=" + event + " mode=" + mode + " look=" + lookCell
                + " upCell=" + SharedData.getHiveUpCell() + " source=" + SharedData.getHiveUpCellSource()
                + " tipping=" + SharedData.isHiveTipping() + " elapsedMs=" + Math.round(actionTime.milliseconds()));
    }
}
