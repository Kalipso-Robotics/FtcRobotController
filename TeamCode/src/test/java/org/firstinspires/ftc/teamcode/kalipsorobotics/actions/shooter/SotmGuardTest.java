package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.junit.Test;

public class SotmGuardTest {
    private static final double CUT_MS = 300;
    private static final Point CELL_B = ShooterConfig.TARGET_POINT_2;

    /** Against the real aim math: move the pose by a small step and see how far the turret angle goes. */
    @Test
    public void turretRate_matchesTheAimWhileDrivingAndTurning() {
        double vx = 0.8, vy = -0.5, omega = Math.toRadians(40) / 1000, dtMs = 0.1;
        Position now = new Position(1200, 500, 0.3);
        // the pivot moves at (vx, vy) only while the robot does not turn, so check the two parts apart
        Position driven = new Position(now.getX() + vx * dtMs, now.getY() + vy * dtMs, now.getTheta());
        assertEquals(aimStepDeg(now, driven) / dtMs * 1000, SotmGuard.turretRateDegS(now, CELL_B, vx, vy, 0), 0.1);
        assertEquals(-40, SotmGuard.turretRateDegS(now, CELL_B, 0, 0, omega), 1e-6);
    }

    private static double aimStepDeg(Position from, Position to) {
        double a = TurretAutoAlign.calculateTargetAngleRad(CELL_B, from, 0), b = TurretAutoAlign.calculateTargetAngleRad(CELL_B, to, 0);
        return MathFunctions.angleWrapDeg(Math.toDegrees(b - a));
    }

    @Test
    public void trackingFastIsFine() {
        assertNull(SotmGuard.sprayRisk(0, 180, 5, -5, CUT_MS));
    }

    @Test
    public void swingingIsNot() {
        assertEquals("turret swinging", SotmGuard.sprayRisk(0, 0, 40, 0, CUT_MS));
        assertEquals("the target jumped", "turret swinging", SotmGuard.sprayRisk(0, 0, 0, -200, CUT_MS));
    }

    @Test
    public void wrapIsSeenBeforeTheTurretGetsThere() {
        double deg = TurretConfig.MAX_TURRET_DEG - 30;
        assertNull(SotmGuard.sprayRisk(deg, 0, 0, 0, CUT_MS));
        assertEquals("turret near wrap", SotmGuard.sprayRisk(deg, 90, 0, 0, CUT_MS));
        assertNull("turning away from the end", SotmGuard.sprayRisk(deg, -90, 0, 0, CUT_MS));
        assertEquals("turret near wrap", SotmGuard.sprayRisk(TurretConfig.MIN_TURRET_DEG + 5, 0, 0, 0, CUT_MS));
    }
}
