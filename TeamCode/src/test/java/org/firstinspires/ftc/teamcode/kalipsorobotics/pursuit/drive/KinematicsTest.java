package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class KinematicsTest {
    private static final double EPS = 1e-9;
    private final Kinematics kinematics = new MecanumKinematics(8, 12);

    @Test
    public void forwardKinematicsUndoesInverseKinematics() {
        ChassisSpeeds out = kinematics.toChassis(kinematics.toWheels(new ChassisSpeeds(28, -12, 1.5)));
        assertEquals(28, out.vx, EPS);
        assertEquals(-12, out.vy, EPS);
        assertEquals(1.5, out.omega, EPS);
    }

    @Test
    public void wheelsTurnTheRightWayForEachMotion() {
        assertArrayEquals(new double[]{1, 1, 1, 1}, kinematics.toWheels(new ChassisSpeeds(1, 0, 0)), EPS);
        assertArrayEquals("left", new double[]{-1, 1, 1, -1}, kinematics.toWheels(new ChassisSpeeds(0, 1, 0)), EPS);
        assertArrayEquals("counterclockwise", new double[]{-10, 10, -10, 10},
                kinematics.toWheels(new ChassisSpeeds(0, 0, 1)), EPS);
    }

    @Test
    public void desaturateKeepsTheRatiosBetweenWheels() {
        double[] wheels = {24, -12, 6, 3};
        Kinematics.desaturate(wheels, 12);
        assertArrayEquals(new double[]{12, -6, 3, 1.5}, wheels, EPS);
    }

    @Test
    public void feedforwardGivesTheVoltsTheModelSays() {
        FollowerConfig config = SimRobot.config();
        double[] volts = new DriveFeedforward(config, kinematics)
                .wheelVolts(new ChassisSpeeds(40, 0, 0), new ChassisSpeeds(80, 0, 0));
        double expected = config.kS + config.kV * 40 + config.kA * 80;
        assertArrayEquals(new double[]{expected, expected, expected, expected}, volts, EPS);
    }

    @Test
    public void fieldAndRobotFramesAreARotationApart() {
        ChassisSpeeds robot = new ChassisSpeeds(10, 0, 0).fieldToRobot(Math.PI / 2);
        assertEquals("driving +x while facing +y is to the right", -10, robot.vy, EPS);
        assertEquals(10, robot.robotToField(Math.PI / 2).vx, EPS);
    }
}
