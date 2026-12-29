package org.firstinspires.ftc.teamcode.kalipsorobotics.test.shooter;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterInterpolationConfig;
import org.junit.Test;

public class ShootOnTheMoveTestTest {
    private static final double HOOD = ShooterConfig.MIN_HOOD; // any allowed hood position

    /** On 2026-12-28 the hood limits moved and every row was left outside them. */
    @Test
    public void theRealTableIsValid() {
        String problem = ShootOnTheMoveTest.tableProblem(ShooterInterpolationConfig.shooterData);
        assertTrue(problem, problem.startsWith("ok"));
    }

    @Test
    public void tableProblem_findsAMissingNumber() {
        assertTrue(ShootOnTheMoveTest.tableProblem(new double[]{800, 50, HOOD, 500, 1100, 51, HOOD, 560}).startsWith("ok"));
        assertTrue(ShootOnTheMoveTest.tableProblem(new double[]{800, 50, HOOD, 1100, 51, HOOD, 560}).startsWith("BROKEN"));
        // Every time of flight missing: 12 numbers still divide by 4, but the rows no longer line up.
        assertTrue(ShootOnTheMoveTest.tableProblem(new double[]{800, 50, HOOD, 1100, 51, HOOD, 1300, 52, HOOD, 1500, 53, HOOD}).startsWith("BROKEN"));
    }

    /** 2973 typed for 0.2973 pinned the hood at MAX_HOOD on 2026-12-26. */
    @Test
    public void tableProblem_findsAHoodWithNoDecimalPoint() {
        assertTrue(ShootOnTheMoveTest.tableProblem(new double[]{847, 49, HOOD, 400, 1116, 50, 2973, 500}).startsWith("BROKEN: hood"));
    }
}
