package org.firstinspires.ftc.teamcode.kalipsorobotics.utilities;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.KServoAutoAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMechInterlockTest;
import org.junit.Test;

public class KServoLimitsTest {
    @Test
    public void clampsToHardLimits() {
        KServo s = new KServo(FlowerMechInterlockTest.fakeServo()).setLimits(0.2, 0.6);
        s.setPosition(0.9);
        assertEquals(0.6, s.getPosition(), 1e-9);
        s.setTargetPosition(0.05);
        assertEquals(0.2, s.getPosition(), 1e-9);
        s.getServo().setPosition(0.9); // raw servo bypasses limits (HoodServoToZero)
        assertEquals(0.9, s.getPosition(), 1e-9);
    }

    /** KServoAutoAction with a wait: the servo does not move until the wait is over. Without one it moves at once. */
    @Test
    public void servoActionWaitsBeforeMoving() throws InterruptedException {
        KServo waitingServo = new KServo(FlowerMechInterlockTest.fakeServo());
        KServoAutoAction waitThenMove = new KServoAutoAction(waitingServo, 0.5, 150);
        waitThenMove.updateCheckDone();
        assertEquals("moved before the wait was over", 0.0, waitingServo.getPosition(), 1e-9);
        Thread.sleep(200);
        waitThenMove.updateCheckDone();
        assertEquals("did not move after the wait", 0.5, waitingServo.getPosition(), 1e-9);

        KServo noWaitServo = new KServo(FlowerMechInterlockTest.fakeServo());
        KServoAutoAction moveNow = new KServoAutoAction(noWaitServo, 0.5);
        moveNow.updateCheckDone();
        assertEquals("the no-wait version should move on its first update", 0.5, noWaitServo.getPosition(), 1e-9);
    }

    /** Wait after the move: the action is not done until the servo is there AND the wait after is over. */
    @Test
    public void servoActionWaitsAfterMoving() throws InterruptedException {
        KServo servo = new KServo(FlowerMechInterlockTest.fakeServo());
        KServoAutoAction moveThenWait = new KServoAutoAction(servo, 0.5, 0, 300);
        KServoAutoAction moveNoWait = new KServoAutoAction(new KServo(FlowerMechInterlockTest.fakeServo()), 0.5);

        // Update both until the no-wait one is done: that is when the servo counts as "there".
        long start = System.currentTimeMillis();
        while (!moveNoWait.updateCheckDone() && System.currentTimeMillis() - start < 5000) {
            moveThenWait.updateCheckDone();
            Thread.sleep(5);
        }
        assertTrue("the no-wait version never finished", moveNoWait.getIsDone());
        assertFalse("done before the wait after the move was over", moveThenWait.updateCheckDone());

        Thread.sleep(350);
        assertTrue("not done after the wait after the move", moveThenWait.updateCheckDone());
    }
}
