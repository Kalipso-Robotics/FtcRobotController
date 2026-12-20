package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class KServoAutoAction extends Action {

    protected KServo kServo;
    protected double targetPos;

    ElapsedTime actionTime;

    // How long to wait (after this action starts, i.e. after its dependencies are done) before moving the servo.
    // 0 = move right away.
    private final double waitBeforeMoveMS;
    // How long to stay "not done" after the servo has reached its target, so actions that depend on this one start
    // later. 0 = done as soon as the servo is there.
    private final double waitAfterMoveMS;

    private boolean servoArrived = false;             // true once the servo has reached targetPos
    private final ElapsedTime sinceArrived = new ElapsedTime(); // time since it got there

    public KServoAutoAction(KServo kServo, double targetPos) {
        this(kServo, targetPos, 0, 0);
    }

    /**
     * Same, but waits waitBeforeMoveMS before moving the servo: saves writing a separate WaitAction.
     * Example: new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS, 200) = lower the flower 200 ms after
     * this action's dependencies are done.
     */
    public KServoAutoAction(KServo kServo, double targetPos, double waitBeforeMoveMS) {
        this(kServo, targetPos, waitBeforeMoveMS, 0);
    }

    /**
     * Waits waitBeforeMoveMS, moves the servo, and once it is there waits waitAfterMoveMS more before it is done.
     * Example: new KServoAutoAction(flowerMech.getServo(), FlowerMech.DOWN_POS, 200, 300) = wait 200 ms, lower the
     * flower, and let the next action start 300 ms after the flower is down.
     */
    public KServoAutoAction(KServo kServo, double targetPos, double waitBeforeMoveMS, double waitAfterMoveMS) {
        this.kServo = kServo;
        this.targetPos = targetPos;
        this.waitBeforeMoveMS = waitBeforeMoveMS;
        this.waitAfterMoveMS = waitAfterMoveMS;
        this.actionTime = new ElapsedTime();
    }

    @Override
    public void update() {
        KLog.d("servo_action", () -> "running update  " + targetPos + "currentTime  " + kServo.getTime() +
                "port number  " + kServo.getPortNumber());
        if (isDone) {
            KLog.d("servo_action", () -> "done for  " + targetPos + "currentTime  " + kServo.getTime() +
                    "port number  " + kServo.getPortNumber());
            return;
        }

        if (!hasStarted) {
            actionTime.reset();
            hasStarted = true;
        }

        // Still in the wait before the move: do nothing yet.
        boolean stillWaiting = actionTime.milliseconds() < waitBeforeMoveMS;
        if (stillWaiting) {
            return;
        }

        KLog.d("servo_action", () -> "not done setting target positions  " + targetPos + "currentTime  " + kServo.getTime() +
                "port number  " + kServo.getPortNumber());
        kServo.setTargetPosition(targetPos);

//        if (Math.abs(kServo.getTargetPosition() - kServo.getCurrentPosition()) < 0.01) {
//            KLog.d("servo_action", "done" + targetPos + "currentPos  " + kServo.getCurrentPosition() +
//                    "port number  " + kServo.getPortNumber());
//            isDone = true;
//        }

        // The servo just got there: start the wait after the move.
        if (!servoArrived && kServo.isDone()) {
            servoArrived = true;
            sinceArrived.reset();
        }

        // Done once the servo is there AND the wait after the move is over.
        boolean waitAfterOver = sinceArrived.milliseconds() >= waitAfterMoveMS;
        isDone = servoArrived && waitAfterOver;
        if (isDone) {
            KLog.d("servo_action", () -> "done" + targetPos + "current time  " + kServo.getTime() +
                    "port number  " + kServo.getPortNumber());
            KLog.d("ActionTime", () -> this.getName() + " done in " + actionTime + " ms");
        }

    }

}
