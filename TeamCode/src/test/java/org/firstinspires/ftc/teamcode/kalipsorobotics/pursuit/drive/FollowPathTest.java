package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;

import org.junit.Test;

import java.util.Arrays;

/** Closed-loop tests on a simulated robot. */
public class FollowPathTest {
    private static final double TOLERANCE = SimRobot.config().positionTolerance;
    private static final double HEADING_TOLERANCE = Math.toRadians(SimRobot.config().headingToleranceDegrees);

    private static Path waypoints(Pose2d... points) {
        return Path.from(points[0]).waypoints(6, Arrays.copyOfRange(points, 1, points.length));
    }

    private static void assertArrived(SimRobot robot, Pose2d goal) {
        assertEquals(Follower.Status.ARRIVED, robot.follower.status());
        assertTrue("position " + robot.pose(), robot.pose().distanceTo(goal) < TOLERANCE);
        assertEquals("heading " + robot.pose(), 0, Math.sin(robot.heading - goal.heading), HEADING_TOLERANCE);
    }

    @Test
    public void straightLineStopsAtTheEndWithoutOvershoot() {
        SimRobot robot = new SimRobot();
        robot.follower.follow(waypoints(new Pose2d(0, 0, 0), new Pose2d(60, 0, 0)));
        double seconds = 0;
        double farthest = 0;
        while (robot.follower.isBusy()) {
            robot.step();
            seconds += SimRobot.DT;
            farthest = Math.max(farthest, robot.x);
        }
        assertTrue("seconds " + seconds, seconds < 2);
        assertTrue("farthest " + farthest, farthest < 60.4);
        assertArrived(robot, new Pose2d(60, 0, 0));
    }

    @Test
    public void curveStaysCloseToThePath() {
        SimRobot robot = new SimRobot();
        robot.follower.follow(waypoints(new Pose2d(0, 0, 0), new Pose2d(48, 0, 0), new Pose2d(48, 48, 0)));
        double worst = 0;
        while (robot.follower.isBusy()) {
            robot.step();
            worst = Math.max(worst, Math.abs(robot.follower.crossTrackError()));
        }
        assertTrue("worst " + worst, worst < 3);
        assertArrived(robot, new Pose2d(48, 48, 0));
    }

    @Test
    public void headingKeepsClosingWhileDrivingAndTurning() {
        SimRobot robot = new SimRobot();
        Pose2d goal = new Pose2d(60, 0, Math.PI / 2);
        robot.follower.follow(waypoints(new Pose2d(0, 0, 0), goal));
        double lastError = Math.PI / 2;
        double worstSideways = 0;
        while (robot.follower.isBusy()) {
            robot.step();
            double error = Math.PI / 2 - robot.heading;
            assertTrue("heading error rose to " + error, error <= lastError + 1e-3);
            lastError = error;
            worstSideways = Math.max(worstSideways, Math.abs(robot.y));
        }
        assertTrue("sideways " + worstSideways, worstSideways < 2.4);
        assertArrived(robot, goal);
    }

    @Test
    public void turnsInPlaceThenDrivesBack() {
        SimRobot robot = new SimRobot();
        Pose2d goal = new Pose2d(0, 0, Math.PI);
        robot.follower.follow(waypoints(
                new Pose2d(0, 0, 0), new Pose2d(24, 0, 0), new Pose2d(24, 0, Math.PI), goal));
        double farthest = 0;
        while (robot.follower.isBusy()) {
            robot.step();
            farthest = Math.max(farthest, robot.x);
        }
        assertEquals(24, farthest, TOLERANCE);
        assertArrived(robot, goal);
    }

    @Test
    public void strafesAndDrivesDiagonally() {
        SimRobot robot = new SimRobot();
        Pose2d goal = new Pose2d(32, -36, 0);
        robot.follower.follow(waypoints(new Pose2d(0, 0, 0), new Pose2d(0, -36, 0), goal));
        assertTrue(robot.run(6) > 0);
        assertArrived(robot, goal);
    }

    @Test
    public void joinsAPathThatStartsSomewhereElse() {
        SimRobot robot = new SimRobot();
        robot.x = -16;
        robot.y = 12;
        Pose2d goal = new Pose2d(40, 0, 0);
        robot.follower.follow(waypoints(new Pose2d(0, 0, 0), goal));
        assertTrue(robot.run(6) > 0);
        assertArrived(robot, goal);
    }

    @Test
    public void stillFinishesWhenTheMeasuredConstantsAreOffByTwentyPercent() {
        for (double error : new double[]{0.8, 1.2}) {
            FollowerConfig right = SimRobot.config();
            SimRobot robot = new SimRobot(SimRobot.config(right.kS, right.kV * error, right.kA / error));
            Pose2d goal = new Pose2d(48, 36, Math.PI / 2);
            robot.follower.follow(waypoints(new Pose2d(0, 0, 0), new Pose2d(48, 0, 0), goal));
            double farthest = 0;
            while (robot.follower.isBusy()) {
                robot.step();
                farthest = Math.max(farthest, robot.y);
            }
            assertTrue("error " + error + " farthest " + farthest, farthest < 36 + TOLERANCE);
            assertArrived(robot, goal);
        }
    }
}
