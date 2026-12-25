package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;
import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.function.BooleanSupplier;

public class IntakePivotRestTest {

    /** Down rests on a hard stop: the servo goes off there, stays off if told down again, and any other move powers it. */
    @Test
    public void pivotServo_restsOnceDown_andPowersOnNextMove() throws InterruptedException {
        boolean[] powered = {false};
        double[] pos = {0};
        Servo servo = (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(),
                new Class<?>[]{Servo.class, PwmControl.class}, (proxy, method, args) -> {
            switch (method.getName()) {
                case "setPosition":
                    pos[0] = (double) args[0];
                    powered[0] = true; // like the hub
                    return null;
                case "setPwmDisable":
                    powered[0] = false;
                    pos[0] -= 0.0003; // the hub reads back a rounded pulse width once off
                    return null;
                case "getPosition":
                    return pos[0];
                case "getPortNumber":
                    return 0;
                default:
                    return null;
            }
        });
        IntakeModule side = new IntakeModule(IntakeSide.BACK, FlowerMechInterlockTest.fakeMotor(), new KServo(servo, 1e6, 255, 0, false), IntakeConfig.SIDE_BACK);

        side.lower();
        side.update();
        assertTrue("still travelling down", powered[0]);
        waitUntil(() -> {
            side.update();
            return !powered[0];
        });
        assertTrue(side.isDown());

        side.lower();
        side.setPivotPosition(IntakeConfig.SIDE_BACK.pivotDownPos);
        side.update();
        assertFalse("down again must not wake it", powered[0]);

        side.raise();
        side.update();
        assertTrue(powered[0]);
        assertEquals(IntakeConfig.SIDE_BACK.pivotUpPos, servo.getPosition(), 1e-9);
    }

    private static void waitUntil(BooleanSupplier condition) throws InterruptedException {
        long deadlineMs = System.currentTimeMillis() + 2000;
        while (!condition.getAsBoolean()) {
            assertTrue("timed out waiting for servo travel", System.currentTimeMillis() < deadlineMs);
            Thread.sleep(1);
        }
    }
}
