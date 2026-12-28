package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * SOTM end to end under the whiteboard's model: odometry samples of a robot driving at constant velocity ->
 * PositionHistory fit -> SOTM.solve -> turret angle (TurretAutoAlign) -> ball released at the sample pose.
 * The ball must land on the Cell. Ball model = the one the shooter is tuned for: launched toward the turret
 * heading, covering the commanded distance in flightTime(distance), plus the robot's velocity.
 */
public class SOTMClosedLoopTest {

    private static final long MS = 1_000_000L;
    private static final long LAST_SAMPLE = 10_000 * MS;

    private ShooterInterpolationDataLookup savedLut;

    @Before
    public void config() {
        savedLut = SOTM.lut;
        SOTM.lut = SOTMTest.linearTofLut();
        SOTMConfig.K = 1;
        SOTMConfig.aimTurret = true;
        SOTMConfig.MAX_ITERATIONS = 6;
    }

    @After
    public void restore() {
        SOTM.lut = savedLut;
    }

    /** Truth: constant velocity, constant heading. t in ms, 0 at the newest sample. */
    private static final class Drive {
        final double x0, y0, th0, vx, vy;

        Drive(double x0, double y0, double th0, double vx, double vy) {
            this.x0 = x0; this.y0 = y0; this.th0 = th0; this.vx = vx; this.vy = vy;
        }

        double x(double t) { return x0 + vx * t; }
        double y(double t) { return y0 + vy * t; }
    }

    /** Miss distance in mm at the Cell, with SOTM on or with the plain static aim. */
    private static double miss(Drive d, Point goal, boolean sotm) {
        PositionHistory history = new PositionHistory(64);
        for (int k = 20; k >= 0; k--) { // 5 ms odometry, 100 ms of history
            double t = -5.0 * k;
            history.record(LAST_SAMPLE + (long) (t * MS), new Position(d.x(t), d.y(t), d.th0));
        }
        PositionHistory.Motion m = history.fit((long) (SOTMConfig.MOTION_FIT_WINDOW_MS * MS));
        SOTM.Solution s = SOTM.solve(goal.getX(), goal.getY(), 0, m);

        double turretRad, shotDistance;
        if (sotm) {
            turretRad = TurretAutoAlign.calculateTargetAngleRad(s.aimHeadingRad, s.releaseHeadingRad, 0);
            shotDistance = s.shotDistanceMM;
        } else {
            Position here = new Position(m.x, m.y, m.theta);
            turretRad = TurretAutoAlign.calculateTargetAngleRad(goal, here, 0);
            shotDistance = here.toPoint().distanceTo(goal);
        }

        // True state at release (= the newest sample).
        double th = d.th0;
        double ox = TurretConfig.ROBOT_REL_TURRET_POINT.getX(), oy = TurretConfig.ROBOT_REL_TURRET_POINT.getY();
        double lx = d.x(0) + Math.cos(th) * ox - Math.sin(th) * oy, ly = d.y(0) + Math.sin(th) * ox + Math.cos(th) * oy;
        double vlx = d.vx, vly = d.vy;

        double dir = th + turretRad;
        double flight = SOTM.lut.timeOfFlightMS(shotDistance);
        double bx = lx + Math.cos(dir) * shotDistance + vlx * flight;
        double by = ly + Math.sin(dir) * shotDistance + vly * flight;
        return Math.hypot(bx - goal.getX(), by - goal.getY());
    }

    @Test
    public void strafingPastTheHive_landsOnTheCell() {
        // 1.2 m/s across the field, ~1.5 m from Cell A.
        Drive d = new Drive(900, 3300, Math.toRadians(-60), 1.2, 0.2);
        double withSotm = miss(d, ShooterConfig.TARGET_POINT_1, true);
        double without = miss(d, ShooterConfig.TARGET_POINT_1, false);
        assertTrue("SOTM miss " + withSotm + " mm", withSotm < 10);
        assertTrue("static aim should miss badly, missed " + without + " mm", without > 300);
    }

    @Test
    public void drivingAway_landsOnTheCell() {
        Drive d = new Drive(1500, 600, Math.toRadians(80), -0.1, -0.8);
        assertTrue(miss(d, ShooterConfig.TARGET_POINT_2, true) < 10);
    }

    @Test
    public void standingStill_isTheStaticAim() {
        Drive d = new Drive(1200, 3000, 0, 0, 0);
        assertTrue(miss(d, ShooterConfig.TARGET_POINT_1, true) < 1e-6);
        // The static aim points from the robot center, not the turret pivot: off by the pivot's few-mm side offset.
        assertTrue(miss(d, ShooterConfig.TARGET_POINT_1, false) < 30);
    }
}
