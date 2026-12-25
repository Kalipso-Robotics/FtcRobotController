package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Heading;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Vector2d;

import org.junit.Test;

import java.util.Arrays;
import java.util.Random;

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

    // Limits

    private static double fastest(SimRobot robot) {
        double fastest = 0;
        while (robot.follower.isBusy()) {
            robot.step();
            fastest = Math.max(fastest, robot.fieldVelocity().speed());
        }
        assertEquals(Follower.Status.ARRIVED, robot.follower.status());
        return fastest;
    }

    @Test
    public void holdingAndJoiningAPathKeepToMaxSpeed() {
        FollowerConfig config = SimRobot.config();
        config.maxSpeed = 20;
        SimRobot holding = new SimRobot(config);
        holding.follower.hold(new Pose2d(100, 0, 0));
        assertEquals(20, fastest(holding), 3);

        SimRobot joining = new SimRobot(config);
        joining.x = -100;
        joining.follower.follow(line(5, 0));
        assertEquals(20, fastest(joining), 3);
    }

    /** A robot at 60 in/s in the middle of a line, with a low grip limit. */
    private static SimRobot atFullSpeed() {
        FollowerConfig config = SimRobot.config();
        config.maxSpeed = 60;
        config.maxAccel = 60;
        SimRobot robot = new SimRobot(config);
        robot.follower.follow(line(120, 0));
        while (robot.x < 50) robot.step();
        return robot;
    }

    private static void assertPushesGently(SimRobot robot) {
        robot.hardestPush = 0;
        for (int i = 0; i < 15; i++) robot.step();
        assertTrue("maxAccel 60, pushed for " + robot.hardestPush, robot.hardestPush < 180);
    }

    @Test
    public void aNewPathStraightAheadKeepsItsSpeed() {
        SimRobot robot = atFullSpeed();
        robot.follower.follow(Path.from(robot.follower.pose()).lineTo(Heading.hold(), new Vector2d(120, 0)));
        for (int i = 0; i < 10; i++) robot.step();
        assertEquals(60, robot.fieldVelocity().speed(), 3);
    }

    @Test
    public void suddenChangesStayNearTheGripLimit() {
        SimRobot stopping = atFullSpeed();
        stopping.follower.hold(stopping.follower.pose());
        assertPushesGently(stopping);

        SimRobot corrected = atFullSpeed();
        corrected.follower.setPose(new Pose2d(corrected.x, 3, 0));
        assertPushesGently(corrected);

        SimRobot turningBack = atFullSpeed();
        turningBack.follower.follow(line(40, 0).lineTo(Heading.hold(), new Vector2d(0, 0)));
        while (turningBack.follower.segment() == 0) turningBack.step();
        assertPushesGently(turningBack);
    }

    // Paths that come back close to themselves

    @Test
    public void finishesPathsThatTurnBackOnThemselves() {
        Path start = Path.from(new Pose2d(0, 0, 0));
        Path[] paths = {
                start.splineTo(Heading.hold(), new Vector2d(40, 0), new Vector2d(0, 12)),
                start.waypoints(6, new Pose2d(40, 0, 0), new Pose2d(40, 3, 0), new Pose2d(0, 3, 0)),
                line(40, 0).lineTo(Heading.hold(), new Vector2d(40, 3)).lineTo(Heading.hold(), new Vector2d(0, 3))};
        for (Path path : paths) {
            SimRobot robot = new SimRobot();
            robot.follower.follow(path);
            double farthest = 0;
            while (robot.follower.isBusy()) {
                robot.step();
                farthest = Math.max(farthest, robot.x);
            }
            assertArrived(robot, path.end());
            assertTrue("turned back at " + farthest, farthest > 35);
        }
    }

    @Test
    public void finishesSplinesThroughRandomPoints() {
        Random random = new Random(1);
        for (int n = 0; n < 200; n++) {
            Vector2d[] points = new Vector2d[3];
            for (int i = 0; i < 3; i++) {
                points[i] = new Vector2d(20 + 100 * random.nextDouble(), 20 + 100 * random.nextDouble());
            }
            SimRobot robot = new SimRobot();
            robot.x = robot.y = 72;
            Path path = Path.from(robot.pose()).splineTo(Heading.hold(), points);
            robot.follower.follow(path);
            assertTrue("spline " + n + " stuck at " + robot.pose(), robot.run(15) > 0);
            assertArrived(robot, path.end());
        }
    }

    private static Path line(double x, double y) {
        return Path.from(new Pose2d(0, 0, 0)).lineTo(Heading.hold(), new Vector2d(x, y));
    }
}
