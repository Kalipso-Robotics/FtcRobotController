package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.stopper;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.pusher.CloseStopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMechInterlockTest;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;
import org.junit.Test;

import java.lang.reflect.Proxy;

public class StopperActionsTest {
    private final Servo servo = FlowerMechInterlockTest.fakeServo();
    private final Stopper stopper = new Stopper(new KServo(servo, 1e6, 255, 0, false));

    private interface HubServo extends Servo, PwmControl { }

    /** Like the hub at OpMode start: the signal is off, and a write of the position it already reads is dropped. */
    @Test
    public void stopperLeftClosedByTheLastOpMode_isPoweredAgain() {
        double[] position = {ModuleConfig.STOPPER_SERVO_CLOSED_POS};
        boolean[] powered = {false};
        HubServo hubServo = (HubServo) Proxy.newProxyInstance(HubServo.class.getClassLoader(), new Class<?>[]{HubServo.class}, (proxy, method, args) -> {
            switch (method.getName()) {
                case "getPosition": return position[0];
                case "setPosition":
                    if (position[0] != (double) args[0]) {
                        position[0] = (double) args[0];
                        powered[0] = true;
                    }
                    return null;
                case "setPwmEnable": powered[0] = true; return null;
                case "getPortNumber": return 0;
                default: return null;
            }
        });
        new Stopper(new KServo(hubServo));
        assertTrue("stopper holds closed", powered[0]);
        assertEquals(ModuleConfig.STOPPER_SERVO_CLOSED_POS, position[0], 1e-9);
    }

    /** A slower measured stopper: the action waits all of STOPPER_OPEN_MS even though KServo says it arrived long ago. */
    @Test
    public void openStopperAction_waitsTheWholeOpenTime() throws Exception {
        double before = IntakeConfig.STOPPER_OPEN_MS;
        IntakeConfig.STOPPER_OPEN_MS = 300;
        try {
            OpenStopperAction open = new OpenStopperAction(stopper);
            long start = System.currentTimeMillis();
            while (!open.updateCheckDone() && System.currentTimeMillis() - start < 2000) {
                Thread.sleep(1);
            }
            long tookMs = System.currentTimeMillis() - start;
            assertTrue("took " + tookMs, tookMs >= 290 && tookMs < 1000);
        } finally {
            IntakeConfig.STOPPER_OPEN_MS = before;
        }
    }

    @Test
    public void openStopperAction_opens() throws Exception {
        OpenStopperAction open = new OpenStopperAction(stopper);
        long deadline = System.currentTimeMillis() + 2000;
        while (!open.updateCheckDone()) {
            assertTrue(System.currentTimeMillis() < deadline);
            Thread.sleep(1);
        }
        assertEquals(ModuleConfig.STOPPER_SERVO_OPEN_POS, servo.getPosition(), 1e-9);
    }

    @Test
    public void closeInstantDone_keepsKServoTargetInSync() {
        stopper.open();
        CloseStopper close = new CloseStopper(stopper);
        assertTrue(close.updateCheckDone());
        assertEquals(ModuleConfig.STOPPER_SERVO_CLOSED_POS, stopper.getStopper().getTargetPosition(), 1e-9);
    }
}
