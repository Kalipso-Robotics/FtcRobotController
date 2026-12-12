package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;

import static org.junit.Assert.assertEquals;

import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.RunIntake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.RunIntakeTime;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;
import org.junit.Before;
import org.junit.Test;

/** Running the whole intake lowers both pivots, so the rollers never spin in the air. */
public class IntakeRunLowersPivotsTest {

    private Servo pivotA;
    private Servo pivotB;
    private Intake intake;

    @Before
    public void setUp() {
        pivotA = FlowerMechInterlockTest.fakeServo();
        pivotB = FlowerMechInterlockTest.fakeServo();
        IntakeModule sideA = new IntakeModule(IntakeSide.FRONT, FlowerMechInterlockTest.fakeMotor(), new KServo(pivotA), IntakeConfig.SIDE_FRONT);
        IntakeModule sideB = new IntakeModule(IntakeSide.BACK, FlowerMechInterlockTest.fakeMotor(), new KServo(pivotB), IntakeConfig.SIDE_BACK);
        intake = new Intake(sideA, sideB, new FlowerMech(new KServo(FlowerMechInterlockTest.fakeServo(), 1e6, 255, 0, false), sideA));
    }

    private void assertBothDown() {
        assertEquals(IntakeConfig.SIDE_FRONT.pivotDownPos, pivotA.getPosition(), 1e-9);
        assertEquals(IntakeConfig.SIDE_BACK.pivotDownPos, pivotB.getPosition(), 1e-9);
    }

    @Test
    public void runIntake_lowersBothSides() {
        new RunIntake(intake).updateCheckDone();
        assertBothDown();
    }

    @Test
    public void runIntakeTime_wholeIntake_lowersBothSides() {
        new RunIntakeTime(intake, 1000, 1).updateCheckDone();
        assertBothDown();
    }

    /** Autos lock the back up: no intake command may move its pivot, but its motor still runs. */
    @Test
    public void lockUp_backPivotNeverMoves_frontStillLowers() {
        IntakeModule back = intake.getModule(IntakeSide.BACK);
        back.lockUp();
        new RunIntakeTime(intake, 1000, 1).updateCheckDone();
        new RunIntakeTime(back, 1000, 1, true).updateCheckDone();
        assertEquals(IntakeConfig.SIDE_FRONT.pivotDownPos, pivotA.getPosition(), 1e-9);
        back.lower();
        back.raise();
        back.setPivotPosition(IntakeConfig.SIDE_BACK.pivotDownPos);
        intake.update();
        assertEquals(IntakeConfig.SIDE_BACK.initPivotPos, pivotB.getPosition(), 1e-9);
        assertEquals(1, back.getPower(), 1e-9);
    }
}
