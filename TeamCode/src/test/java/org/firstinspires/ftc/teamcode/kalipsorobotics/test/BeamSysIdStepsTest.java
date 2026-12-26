package org.firstinspires.ftc.teamcode.kalipsorobotics.test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.List;

public class BeamSysIdStepsTest {
    private final List<BeamSysIdOpMode.Step> steps = BeamSysIdOpMode.buildSteps();

    @Test
    public void everyGroupFillsTheRobotAndEmptiesIt() {
        int held = 0;
        int done = 0;
        for (int i = 0; (i = BeamSysIdOpMode.nextPossible(steps, i, held)) < steps.size(); i++) {
            BeamSysIdOpMode.Step step = steps.get(i);
            if (step.isOut) {
                assertEquals(BeamSysIdOpMode.CAPACITY, held);
            }
            held = step.isOut ? 0 : held + step.front + step.back;
            done++;
        }
        assertEquals(steps.size(), done); // nothing skipped when all goes as asked
        assertEquals(0, held);
    }

    @Test
    public void everyStepReadsDifferentFromTheOneBefore() {
        int held = 0;
        String before = "";
        for (BeamSysIdOpMode.Step step : steps) {
            String text = BeamSysIdOpMode.stepText(step, held);
            assertNotEquals(before, text);
            before = text;
            held = step.isOut ? 0 : held + step.front + step.back;
        }
        assertEquals("ADD ball 2 of 4 to the FRONT: hold RT", BeamSysIdOpMode.stepText(steps.get(2), 1));
    }

    @Test
    public void aRobotFilledEarlyGoesStraightToAllOut() {
        assertTrue(steps.get(BeamSysIdOpMode.nextPossible(steps, 2, 4)).isOut);
    }

    @Test
    public void anEmptyRobotSkipsAllOut() {
        assertEquals(6, BeamSysIdOpMode.nextPossible(steps, 5, 0)); // 0 = empty run, 1-4 = singles, 5 = all out
    }

    @Test
    public void aMistakeRestartsItsOwnGroupAndSkipGoesToTheNext() {
        assertEquals(1, BeamSysIdOpMode.groupStart(steps, 4));
        assertEquals(6, BeamSysIdOpMode.nextGroup(steps, 3));
    }
}
