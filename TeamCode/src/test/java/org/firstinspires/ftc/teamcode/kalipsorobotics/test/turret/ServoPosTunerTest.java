package org.firstinspires.ftc.teamcode.kalipsorobotics.test.turret;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class ServoPosTunerTest {
    /** One at a time: changing one servo never powers the other. */
    @Test
    public void oneAtATime_powersOnlyTheChangedServo() {
        for (boolean bothSent : new boolean[]{false, true}) {
            assertEquals(ServoPosTuner.ONLY_1, ServoPosTuner.servosToPower(false, bothSent, true, false, 200));
            assertEquals(ServoPosTuner.ONLY_2, ServoPosTuner.servosToPower(false, bothSent, false, true, 200));
            assertEquals(ServoPosTuner.NONE, ServoPosTuner.servosToPower(false, bothSent, true, true, 0));
            assertEquals(ServoPosTuner.NONE, ServoPosTuner.servosToPower(false, bothSent, false, false, 0));
        }
    }

    /** Both: only when lined up, and again after one of them was off. */
    @Test
    public void both_onlyWhenLinedUp() {
        assertEquals(ServoPosTuner.BOTH, ServoPosTuner.servosToPower(true, false, false, false, 2));
        assertEquals(ServoPosTuner.NONE, ServoPosTuner.servosToPower(true, true, false, false, 2));
        assertEquals(ServoPosTuner.BOTH, ServoPosTuner.servosToPower(true, true, true, false, -2));
        assertEquals(ServoPosTuner.NONE, ServoPosTuner.servosToPower(true, false, true, true, -90));
    }
}
