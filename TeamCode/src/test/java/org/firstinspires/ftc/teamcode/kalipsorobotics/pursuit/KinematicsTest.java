package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class KinematicsTest {
    private final Kinematics kinematics = new MecanumKinematics(232, 264);

    @Test
    public void forwardKinematicsUndoesInverseKinematics() {
        ChassisSpeeds in = new ChassisSpeeds(700, -300, 1.5);
        ChassisSpeeds out = kinematics.toChassis(kinematics.toWheels(in));
        assertEquals(in.vx, out.vx, 1e-9);
        assertEquals(in.vy, out.vy, 1e-9);
        assertEquals(in.omega, out.omega, 1e-9);
    }

    @Test
    public void wheelSignsMatchTheOldFollower() {
        assertTrue(kinematics.toWheels(new ChassisSpeeds(0, 1, 0))[0] > 0);
        assertTrue(kinematics.toWheels(new ChassisSpeeds(0, 1, 0))[1] < 0);
        assertTrue(kinematics.toWheels(new ChassisSpeeds(0, 0, 1))[0] > 0);
        assertTrue(kinematics.toWheels(new ChassisSpeeds(0, 0, 1))[1] < 0);
    }

    @Test
    public void desaturateKeepsTheRatiosBetweenWheels() {
        double[] wheels = {24, -12, 6, 3};
        Kinematics.desaturate(wheels, 12);
        assertEquals(12, wheels[0], 1e-9);
        assertEquals(-6, wheels[1], 1e-9);
        assertEquals(3, wheels[2], 1e-9);
        assertEquals(1.5, wheels[3], 1e-9);
    }

    @Test
    public void feedforwardGivesTheVoltsTheModelSays() {
        DriveFeedforward feedforward = new DriveFeedforward(SimRobot.FORWARD, SimRobot.STRAFE, SimRobot.TURN);
        double[] volts = feedforward.wheelVolts(kinematics,
                new ChassisSpeeds(1000, 0, 0), new ChassisSpeeds(2000, 0, 0));
        double expected = SimRobot.FORWARD.kS + SimRobot.FORWARD.kV * 1000 + SimRobot.FORWARD.kA * 2000;
        for (double v : volts) {
            assertEquals(expected, v, 1e-9);
        }
    }
}
