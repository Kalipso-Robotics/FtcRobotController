package org.firstinspires.ftc.teamcode.kalipsorobotics.decode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;

import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter.ShootAllAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Stopper;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMech;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.FlowerMechInterlockTest;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.IntakeSide;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.junit.After;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Method;

public class TeleOpRedAutoFireTest {
    private final TeleOpRed teleOp = new TeleOpRed();
    private int velocityReads = 0;

    private Field field(String name) throws Exception {
        Field f = TeleOpRed.class.getDeclaredField(name);
        f.setAccessible(true);
        return f;
    }

    /** One loop. Returns whether it starts a shot. */
    private boolean loop(boolean togglePressed) throws Exception {
        field("toggleAutoFirePressed").set(teleOp, togglePressed);
        Method update = TeleOpRed.class.getDeclaredMethod("updateAutoFire");
        update.setAccessible(true);
        return (boolean) update.invoke(teleOp);
    }

    @After
    public void restore() {
        SharedData.setShotMotion(null);
    }

    @Test
    public void off_readsNoVelocity_andTheButtonStillTurnsItOnAndOff() throws Exception {
        SharedData.setShotMotion(() -> {
            velocityReads++;
            return new PositionHistory.Motion(System.nanoTime(), 0, 0, 0, 0, 0, 0, 0, 0, 0);
        });
        field("autoFireEnabled").set(teleOp, false);
        field("intakeRunHeld").set(teleOp, true); // blocks a start before it needs any hardware

        assertFalse(loop(false));
        assertEquals(0, velocityReads);
        assertEquals("OFF (GP1 Y)", field("autoFireText").get(teleOp));

        assertFalse(loop(true));
        assertEquals(1, velocityReads);
        assertEquals("wait: driver using intake", field("autoFireText").get(teleOp));

        assertFalse(loop(true));
        assertEquals("OFF (GP1 Y)", field("autoFireText").get(teleOp));
    }

    /** Up for the shot, down again when it is over or cancelled, and not touched again after that. */
    @Test
    public void intakesComeDownAfterTheShot() throws Exception {
        Servo front = FlowerMechInterlockTest.fakeServo(), back = FlowerMechInterlockTest.fakeServo(), arm = FlowerMechInterlockTest.fakeServo();
        IntakeModule sideFront = new IntakeModule(IntakeSide.FRONT, FlowerMechInterlockTest.fakeMotor(), new KServo(front), IntakeConfig.SIDE_FRONT);
        IntakeModule sideBack = new IntakeModule(IntakeSide.BACK, FlowerMechInterlockTest.fakeMotor(), new KServo(back), IntakeConfig.SIDE_BACK);
        Intake intake = new Intake(sideFront, sideBack, new FlowerMech(new KServo(arm), sideFront));
        arm.setPosition(FlowerMech.UP_POS);
        field("intake").set(teleOp, intake);
        Method handleIntake = TeleOpRed.class.getDeclaredMethod("handleIntake");
        handleIntake.setAccessible(true);
        intake.raise(); // as the shot does
        field("intakeUpForShot").set(teleOp, true);

        field("shootAllActionPressed").set(teleOp, true); // the shot has the intake
        handleIntake.invoke(teleOp);
        assertEquals(IntakeConfig.SIDE_FRONT.pivotUpPos, sideFront.getPivotPosition(), 1e-9);
        assertEquals(IntakeConfig.SIDE_BACK.pivotUpPos, sideBack.getPivotPosition(), 1e-9);

        field("shootAllActionPressed").set(teleOp, false);
        handleIntake.invoke(teleOp);
        assertEquals(IntakeConfig.SIDE_FRONT.pivotDownPos, sideFront.getPivotPosition(), 1e-9);
        assertEquals(IntakeConfig.SIDE_BACK.pivotDownPos, sideBack.getPivotPosition(), 1e-9);

        intake.raise(); // the driver's GP2 stick
        handleIntake.invoke(teleOp);
        assertEquals("stays up", IntakeConfig.SIDE_BACK.pivotUpPos, sideBack.getPivotPosition(), 1e-9);
    }

    /** The feed is over but the stopper is still closing: the intakes already come down. */
    @Test
    public void intakesComeDownWhenTheFeedEnds() throws Exception {
        IntakeModule sideFront = new IntakeModule(IntakeSide.FRONT, FlowerMechInterlockTest.fakeMotor(), new KServo(FlowerMechInterlockTest.fakeServo()), IntakeConfig.SIDE_FRONT);
        IntakeModule sideBack = new IntakeModule(IntakeSide.BACK, FlowerMechInterlockTest.fakeMotor(), new KServo(FlowerMechInterlockTest.fakeServo()), IntakeConfig.SIDE_BACK);
        Servo arm = FlowerMechInterlockTest.fakeServo();
        Intake intake = new Intake(sideFront, sideBack, new FlowerMech(new KServo(arm), sideFront));
        arm.setPosition(FlowerMech.UP_POS);
        ShootAllAction shot = new ShootAllAction(null, new Stopper(new KServo(FlowerMechInterlockTest.fakeServo())), intake, null, null, null);
        field("intake").set(teleOp, intake);
        field("shootAllAction").set(teleOp, shot);
        Method handleIntake = TeleOpRed.class.getDeclaredMethod("handleIntake");
        handleIntake.setAccessible(true);
        intake.raise(); // as the shot does
        field("intakeUpForShot").set(teleOp, true);

        handleIntake.invoke(teleOp);
        assertEquals("up while feeding", IntakeConfig.SIDE_FRONT.pivotUpPos, sideFront.getPivotPosition(), 1e-9);
        assertEquals("up while feeding", IntakeConfig.SIDE_BACK.pivotUpPos, sideBack.getPivotPosition(), 1e-9);

        shot.getFeedTime().setIsDone(true);
        handleIntake.invoke(teleOp);
        assertFalse("the shot itself is not over", shot.getIsDone());
        assertEquals(IntakeConfig.SIDE_FRONT.pivotDownPos, sideFront.getPivotPosition(), 1e-9);
        assertEquals(IntakeConfig.SIDE_BACK.pivotDownPos, sideBack.getPivotPosition(), 1e-9);
    }
}
