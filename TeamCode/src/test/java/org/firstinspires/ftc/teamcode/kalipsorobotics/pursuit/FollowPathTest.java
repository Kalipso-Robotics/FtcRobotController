package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Arrays;

public class FollowPathTest {
    private static final double TOLERANCE_MM = DriveConstants.POSITION_TOLERANCE_MM;
    private static final double TOLERANCE_RAD = Math.toRadians(DriveConstants.HEADING_TOLERANCE_DEG);

    private static void follow(SimRobot robot, boolean holdEnd, Pose2d... waypoints) {
        robot.drive.follow(Arrays.asList(waypoints), holdEnd);
    }

    private static void assertAt(SimRobot robot, Pose2d goal) {
        assertTrue("position " + robot.pose(), robot.pose().distanceTo(goal) < TOLERANCE_MM);
        assertEquals("heading " + robot.pose(), 0, Math.sin(robot.heading - goal.heading), TOLERANCE_RAD);
    }

    @Test
    public void straightLineStopsAtTheEndWithoutOvershoot() {
        SimRobot robot = new SimRobot();
        follow(robot, false, new Pose2d(0, 0, 0), new Pose2d(1500, 0, 0));
        double farthest = 0;
        double seconds = -1;
        for (double t = 0; t < 5 && seconds < 0; t += SimRobot.DT) {
            robot.step();
            farthest = Math.max(farthest, robot.x);
            if (robot.drive.atGoal()) {
                seconds = t;
            }
        }
        assertTrue("finished", seconds > 0);
        assertTrue("seconds " + seconds, seconds < 2.0);
        assertTrue("farthest " + farthest, farthest < 1500 + 10);
        assertAt(robot, new Pose2d(1500, 0, 0));
    }

    @Test
    public void curveStaysCloseToThePath() {
        SimRobot robot = new SimRobot();
        follow(robot, false, new Pose2d(0, 0, 0), new Pose2d(1200, 0, 0), new Pose2d(1200, 1200, 0));
        double worst = 0;
        boolean done = false;
        for (double t = 0; t < 6 && !done; t += SimRobot.DT) {
            robot.step();
            double offPath = robot.x < 1200 ? Math.min(Math.abs(robot.y), Math.hypot(robot.x - 1200, robot.y))
                    : robot.x - 1200;
            if (robot.y > 0) {
                offPath = Math.min(Math.abs(offPath), Math.max(0, 1200 - robot.x));
            }
            worst = Math.max(worst, Math.abs(offPath));
            done = robot.drive.atGoal();
        }
        assertTrue(done);
        assertTrue("worst " + worst, worst < 120);
        assertAt(robot, new Pose2d(1200, 1200, 0));
    }

    @Test
    public void headingKeepsClosingWhileDrivingAndTurning() {
        SimRobot robot = new SimRobot();
        Pose2d goal = new Pose2d(1500, 0, Math.PI / 2);
        follow(robot, false, new Pose2d(0, 0, 0), goal);
        double lastError = Math.PI / 2;
        double worstSideways = 0;
        boolean done = false;
        for (double t = 0; t < 5 && !done; t += SimRobot.DT) {
            robot.step();
            double error = Math.PI / 2 - robot.heading;
            assertTrue("heading error rose to " + error + " at t=" + t, error <= lastError + 1e-3);
            lastError = error;
            worstSideways = Math.max(worstSideways, Math.abs(robot.y));
            done = robot.drive.atGoal();
        }
        assertTrue(done);
        assertTrue("sideways " + worstSideways, worstSideways < 60);
        assertAt(robot, goal);
    }

    @Test
    public void turnsInPlaceThenDrivesBack() {
        SimRobot robot = new SimRobot();
        Pose2d goal = new Pose2d(0, 0, Math.PI);
        follow(robot, false, new Pose2d(0, 0, 0), new Pose2d(600, 0, 0), new Pose2d(600, 0, Math.PI), goal);
        double farthest = 0;
        boolean done = false;
        for (double t = 0; t < 8 && !done; t += SimRobot.DT) {
            robot.step();
            farthest = Math.max(farthest, robot.x);
            done = robot.drive.atGoal();
        }
        assertTrue(done);
        assertTrue("farthest " + farthest, farthest > 600 - TOLERANCE_MM && farthest < 600 + TOLERANCE_MM);
        assertAt(robot, goal);
    }

    @Test
    public void strafesAndDrivesDiagonally() {
        SimRobot robot = new SimRobot();
        Pose2d goal = new Pose2d(800, -900, 0);
        follow(robot, false, new Pose2d(0, 0, 0), new Pose2d(0, -900, 0), goal);
        assertTrue(robot.runToGoal(6) > 0);
        assertAt(robot, goal);
    }

    @Test
    public void startsFromWhereTheRobotIs() {
        SimRobot robot = new SimRobot();
        robot.x = -400;
        robot.y = 300;
        Pose2d goal = new Pose2d(1000, 0, 0);
        follow(robot, false, new Pose2d(0, 0, 0), goal);
        assertTrue(robot.runToGoal(6) > 0);
        assertAt(robot, goal);
    }

    @Test
    public void withoutHoldEndTheMotorsStopAtTheGoal() {
        SimRobot robot = new SimRobot();
        follow(robot, false, new Pose2d(0, 0, 0), new Pose2d(600, 0, 0));
        assertTrue(robot.runToGoal(5) > 0);
        robot.x += 300;
        for (int i = 0; i < 100; i++) {
            robot.step();
        }
        assertTrue(robot.drive.atGoal());
        assertTrue("left alone at " + robot.x, robot.x > 850);
    }

    @Test
    public void holdEndComesBackAfterAShove() {
        SimRobot robot = new SimRobot();
        Pose2d goal = new Pose2d(600, 0, 0);
        follow(robot, true, new Pose2d(0, 0, 0), goal);
        assertTrue(robot.runToGoal(5) > 0);
        robot.x += 200;
        robot.y -= 150;
        robot.heading += 0.6;
        for (int i = 0; i < 150; i++) {
            robot.step();
        }
        assertTrue(robot.drive.atGoal());
        assertTrue("position " + robot.pose(), robot.pose().distanceTo(goal) < 15);
        assertEquals(0, robot.heading, Math.toRadians(2));
    }

    @Test
    public void holdKeepsAPoseWithoutAPath() {
        SimRobot robot = new SimRobot();
        robot.drive.hold(new Pose2d(100, 50, 0.3));
        assertFalse(robot.drive.atGoal());
        for (int i = 0; i < 150; i++) {
            robot.step();
        }
        assertTrue(robot.pose().distanceTo(new Pose2d(100, 50, 0)) < 15);
        assertEquals(0.3, robot.heading, Math.toRadians(2));
    }

    @Test
    public void stillFinishesWhenTheMeasuredConstantsAreOffByTwentyPercent() {
        for (double error : new double[]{0.8, 1.2}) {
            DriveFeedforward wrong = new DriveFeedforward(
                    new DriveFeedforward.Axis(SimRobot.FORWARD.kS, SimRobot.FORWARD.kV * error, SimRobot.FORWARD.kA / error),
                    new DriveFeedforward.Axis(SimRobot.STRAFE.kS, SimRobot.STRAFE.kV * error, SimRobot.STRAFE.kA / error),
                    new DriveFeedforward.Axis(SimRobot.TURN.kS, SimRobot.TURN.kV * error, SimRobot.TURN.kA / error));
            SimRobot robot = new SimRobot(wrong);
            Pose2d goal = new Pose2d(1200, 900, Math.PI / 2);
            follow(robot, false, new Pose2d(0, 0, 0), new Pose2d(1200, 0, 0), goal);
            double farthest = 0;
            boolean done = false;
            for (double t = 0; t < 6 && !done; t += SimRobot.DT) {
                robot.step();
                farthest = Math.max(farthest, robot.y);
                done = robot.drive.atGoal();
            }
            assertTrue("error " + error, done);
            assertTrue("error " + error + " farthest " + farthest, farthest < 900 + TOLERANCE_MM);
            assertAt(robot, goal);
        }
    }
}
