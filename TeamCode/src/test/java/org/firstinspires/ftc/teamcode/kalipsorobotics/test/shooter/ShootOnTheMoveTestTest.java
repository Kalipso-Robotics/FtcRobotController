package org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter;

import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ShootOnTheMoveTestTest {
    @Test
    public void tableProblem_findsAMissingNumber() {
        assertTrue(ShootOnTheMoveTest.tableProblem(new double[]{800, 50, 0.2, 500, 1100, 51, 0.2, 560}).startsWith("ok"));
        assertTrue(ShootOnTheMoveTest.tableProblem(new double[]{800, 50, 0.2, 1100, 51, 0.2, 560}).startsWith("BROKEN"));
        // Every time of flight missing: 12 numbers still divide by 4, but the rows no longer line up.
        assertTrue(ShootOnTheMoveTest.tableProblem(new double[]{800, 50, 0.2, 1100, 51, 0.2, 1300, 52, 0.2, 1500, 53, 0.2}).startsWith("BROKEN"));
    }
}
