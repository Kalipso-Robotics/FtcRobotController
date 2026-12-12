package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ModuleConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMechInterlockTest;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;
import org.junit.Before;
import org.junit.Test;

import java.util.function.BooleanSupplier;

/**
 * FlowerLower / FlowerRaise (TeleOp GP1 dpad down toggle). The flower servo is slow enough (100 ms per full move,
 * x1.25 margin in KServo) to check "not done while travelling"; the intake pivots are near-instant.
 */
public class FlowerActionsTest {
    private static final double FLOWER_DEG_PER_SEC = 2550; // 255 deg range: 100 ms per full move

    private final Servo flowerServo = FlowerMechInterlockTest.fakeServo();
    private IntakeModule flowerSide;
    private Intake intake;

    @Before
    public void setUp() {
        IntakeModule sideA = new IntakeModule(IntakeSide.FRONT, FlowerMechInterlockTest.fakeMotor(),
                new KServo(FlowerMechInterlockTest.fakeServo(), 1e6, 255, 0, false), IntakeConfig.SIDE_FRONT);
        IntakeModule sideB = new IntakeModule(IntakeSide.BACK, FlowerMechInterlockTest.fakeMotor(),
                new KServo(FlowerMechInterlockTest.fakeServo(), 1e6, 255, 0, false), IntakeConfig.SIDE_BACK);
        flowerSide = ModuleConfig.FLOWER_SIDE == IntakeSide.FRONT ? sideA : sideB;
        FlowerMech flowerMech = new FlowerMech(new KServo(flowerServo, FLOWER_DEG_PER_SEC, 255, 0, false), flowerSide);
        intake = new Intake(sideA, sideB, flowerMech);
    }

    private void lowerFlowerSide() throws InterruptedException {
        flowerSide.lower();
        waitUntil(flowerSide::isDown);
    }

    @Test
    public void raise_movesServoUp_andFinishesAfterTravel() throws InterruptedException {
        FlowerRaise raise = new FlowerRaise(intake);

        assertFalse("still travelling", raise.updateCheckDone());
        assertEquals(FlowerMech.UP_POS, flowerServo.getPosition(), 1e-9);

        waitUntil(raise::updateCheckDone);
        assertTrue(intake.getFlower().isUp());
    }

    @Test
    public void lower_withIntakeSideDown_movesServoDown_andFinishesAfterTravel() throws InterruptedException {
        lowerFlowerSide();
        FlowerLower lower = new FlowerLower(intake);

        assertFalse("still travelling", lower.updateCheckDone());
        assertEquals(FlowerMech.DOWN_POS, flowerServo.getPosition(), 1e-9);

        waitUntil(lower::updateCheckDone);
        assertFalse(lower.wasBlocked());
        assertTrue(intake.getFlower().isDown());
    }

    @Test
    public void lower_withIntakeSideUp_isBlocked_andDoesNotMove() throws InterruptedException {
        waitUntil(new FlowerRaise(intake)::updateCheckDone);
        FlowerLower lower = new FlowerLower(intake);

        assertTrue("blocked finishes at once", lower.updateCheckDone());
        assertTrue(lower.wasBlocked());
        assertEquals(FlowerMech.UP_POS, flowerServo.getPosition(), 1e-9);
    }

    @Test
    public void lowerThenRaise_endsUp() throws InterruptedException {
        lowerFlowerSide();
        waitUntil(new FlowerLower(intake)::updateCheckDone);
        assertTrue(intake.getFlower().isDown());

        waitUntil(new FlowerRaise(intake)::updateCheckDone);
        assertTrue(intake.getFlower().isUp());
        assertEquals(FlowerMech.UP_POS, flowerServo.getPosition(), 1e-9);
    }

    @Test
    public void newActionEveryLoop_holdsTarget() throws InterruptedException {
        // TeleOp handleFlower() creates a fresh action every loop: repeated ones must keep the same target.
        lowerFlowerSide();
        for (int i = 0; i < 20; i++) {
            new FlowerLower(intake).updateCheckDone();
            assertEquals(FlowerMech.DOWN_POS, flowerServo.getPosition(), 1e-9);
            Thread.sleep(1);
        }
        waitUntil(new FlowerLower(intake)::updateCheckDone);
        assertTrue(intake.getFlower().isDown());
    }

    private static void waitUntil(BooleanSupplier condition) throws InterruptedException {
        long deadlineMs = System.currentTimeMillis() + 2000;
        while (!condition.getAsBoolean()) {
            assertTrue("timed out waiting for servo travel", System.currentTimeMillis() < deadlineMs);
            Thread.sleep(1);
        }
    }
}
