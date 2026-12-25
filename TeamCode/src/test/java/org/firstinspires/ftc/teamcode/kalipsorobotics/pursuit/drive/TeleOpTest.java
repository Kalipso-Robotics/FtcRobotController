package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.Follower.Status;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Heading;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Vector2d;

import org.junit.Test;

public class TeleOpTest {
    private static final double LEFT = Math.PI / 2;

    private final SimRobot robot = new SimRobot();
    private final Follower follower = robot.follower;

    private void steps(int count) {
        for (int i = 0; i < count; i++) robot.step();
    }

    private void assertMoves(double x, double y, double turn) {
        steps(25);
        ChassisSpeeds velocity = robot.fieldVelocity();
        double speed = Math.max(1, velocity.speed());
        assertEquals("x", x, velocity.vx / speed, 0.05);
        assertEquals("y", y, velocity.vy / speed, 0.05);
        assertEquals("turn", turn, Math.signum(velocity.omega), 0);
    }

    @Test
    public void robotCentricFollowsTheRobot() {
        robot.heading = LEFT;
        follower.drive(0.5, 0, 0);
        assertMoves(0, 1, 0);
    }

    @Test
    public void leftIsTheRobotsLeft() {
        robot.heading = LEFT;
        follower.drive(0, 0.5, 0);
        assertMoves(-1, 0, 0);
    }

    @Test
    public void positiveTurnIsCounterclockwise() {
        follower.drive(0, 0, 0.5);
        assertMoves(0, 0, 1);
    }

    @Test
    public void fieldCentricFollowsTheDriverHoweverTheRobotIsTurned() {
        for (double heading : new double[]{0, 1, LEFT, 3}) {
            SimRobot robot = new SimRobot();
            robot.heading = heading;
            robot.follower.driveFieldCentric(0.5, 0, 0, Math.PI);
            for (int i = 0; i < 25; i++) robot.step();
            ChassisSpeeds velocity = robot.fieldVelocity();
            assertEquals("a driver who faces -x pushes forward", Math.PI,
                    Math.abs(Math.atan2(velocity.vy, velocity.vx)), 0.15);
        }
    }

    @Test
    public void fieldCentricLeftIsTheDriversLeft() {
        follower.driveFieldCentric(0, 0.5, 0, LEFT);
        assertMoves(-1, 0, 0);
    }

    @Test
    public void fullStickIsFullPowerAndHalfStickIsHalfTheSpeed() {
        follower.drive(1, 0, 0);
        steps(1);
        assertArrayEquals(new double[]{1, 1, 1, 1}, follower.wheelPowers(), 1e-9);
        steps(100);
        double full = follower.speed();
        follower.drive(0.5, 0, 0);
        steps(100);
        assertEquals(full / 2, follower.speed(), 1);
    }

    @Test
    public void lettingGoOfTheSticksTurnsTheMotorsOff() {
        follower.drive(1, 0.5, -0.3);
        steps(25);
        follower.drive(0, 0, 0);
        steps(1);
        assertArrayEquals(new double[4], follower.wheelPowers(), 0);
    }

    @Test
    public void aLockedAxisDrivesToItsTargetWhileTheSticksDriveTheOther() {
        follower.lockY(20);
        follower.driveFieldCentric(0.4, -1, 0, 0);
        steps(100);
        assertEquals(20, robot.y, 1);
        assertTrue("x " + robot.x, robot.x > 60);
        assertEquals("the sticks still have the heading", 0, robot.heading, 0.05);
    }

    @Test
    public void aLockIsOnTheFieldWhicheverWayTheDriverFacesAndTheRobotTurns() {
        robot.heading = 2;
        follower.lockX(15);
        follower.driveFieldCentric(0, 0, 0.3, Math.PI);
        steps(150);
        assertEquals(15, robot.x, 1);
        assertTrue("still turning", robot.fieldVelocity().omega > 1);
    }

    @Test
    public void aLockedHeadingHoldsAtFullSpeedAndTurnsTheShortWay() {
        robot.heading = 3;
        follower.lockHeading(-3);
        double farthest = 0;
        for (int i = 0; i < 100; i++) {
            follower.driveFieldCentric(1, 1, 1, 0);
            robot.step();
            farthest = Math.max(farthest, Math.abs(Heading.turn(robot.heading, -3)));
        }
        assertTrue("never more than the 0.28 rad it started with: " + farthest, farthest < 0.3);
        assertEquals("the lock gets power before the sticks", 0, Heading.turn(robot.heading, -3), Math.toRadians(4));
        assertTrue(robot.fieldVelocity().speed() > 50);
    }

    @Test
    public void allLockedHoldsAPoseAgainstAShove() {
        follower.lockX(10);
        follower.lockY(-5);
        follower.lockHeading(1);
        follower.drive(0, 0, 0);
        assertFalse(follower.atLocks());
        steps(150);
        assertTrue(follower.atLocks());
        robot.x += 6;
        robot.heading -= 0.5;
        steps(1);
        assertFalse(follower.atLocks());
        steps(150);
        assertTrue("" + robot.pose(), robot.pose().distanceTo(new Pose2d(10, -5, 0)) < 0.6);
        assertEquals(1, robot.heading, Math.toRadians(2));
    }

    @Test
    public void lockingAtFullSpeedStaysNearTheGripLimit() {
        follower.drive(0, 1, 0);
        steps(100);
        follower.lockY(robot.y);
        robot.hardestPush = 0;
        steps(20);
        assertTrue("maxAccel 170, pushed for " + robot.hardestPush, robot.hardestPush < 340);
        steps(150);
        assertTrue(follower.atLocks());
    }

    @Test
    public void lockingXAndYTogetherKeepsToTheLimitsOfOnePath() {
        FollowerConfig config = SimRobot.config();
        config.maxSpeed = 20;
        config.maxAccel = 60;
        SimRobot robot = new SimRobot(config);
        robot.follower.lockX(60);
        robot.follower.lockY(60);
        robot.follower.drive(0, 0, 0);
        for (int i = 0; i < 300; i++) {
            robot.step();
            assertTrue("speed " + robot.follower.speed(), robot.follower.speed() < 21);
            assertTrue(robot.follower.targetAcceleration().speed() < 60.001);
        }
        assertTrue(robot.follower.atLocks());
    }

    @Test
    public void aSecondLockLeavesTheFirstOneRoomToBrake() {
        for (double left : new double[]{10, 15, 20}) {
            for (double heading : new double[]{0, Math.PI / 4, LEFT}) {
                SimRobot robot = new SimRobot();
                robot.heading = heading;
                robot.follower.lockX(100);
                robot.follower.lockHeading(heading);
                robot.follower.drive(0, 0, 0);
                while (robot.x < 100 - left) robot.step();
                robot.follower.lockY(100);
                double farthest = 0;
                for (int i = 0; i < 200; i++) {
                    robot.step();
                    farthest = Math.max(farthest, robot.x);
                    assertTrue(robot.follower.targetAcceleration().speed() < 170.001);
                }
                assertTrue(left + " in left, heading " + heading + ", went to " + farthest, farthest < 101.5);
                assertTrue(robot.follower.atLocks());
            }
        }
    }

    @Test
    public void correctingTheHeadingWhileALockDrivesDoesNotShoveTheRobot() {
        follower.lockX(400);
        follower.drive(0, 0, 0);
        steps(100);
        robot.hardestPush = 0;
        follower.setPose(new Pose2d(robot.x, robot.y, Math.PI));
        steps(10);
        assertTrue("maxAccel 170, pushed for " + robot.hardestPush, robot.hardestPush < 340);
    }

    @Test
    public void aLockTargetThatIsNotANumberKeepsTheLastOne() {
        follower.lockHeading(1);
        follower.lockHeading(Double.NaN);
        follower.lockX(Double.POSITIVE_INFINITY);
        follower.drive(0, 0, 0);
        assertFalse(follower.xLocked());
        steps(100);
        assertEquals(1, robot.heading, Math.toRadians(2));
    }

    @Test
    public void headingErrorIsToTheLockedHeading() {
        follower.lockHeading(1);
        follower.drive(0, 0, 0);
        steps(1);
        assertEquals(1, follower.headingError(), 0.01);
    }

    @Test
    public void unlockingGivesTheAxisBackToTheSticks() {
        follower.lockX(10);
        follower.lockY(0);
        follower.lockHeading(0);
        assertTrue(follower.xLocked() && follower.yLocked() && follower.headingLocked());
        follower.unlockX();
        assertFalse(follower.xLocked());
        follower.unlockAll();
        assertFalse(follower.yLocked() || follower.headingLocked());
        assertTrue("nothing left to reach", follower.atLocks());
        follower.drive(0, 0, 0);
        steps(20);
        assertArrayEquals(new double[4], follower.wheelPowers(), 0);
        assertEquals(0, robot.x, 0);
    }

    @Test
    public void theLastCallBetweenAPathAndTheSticksWins() {
        Path line = Path.from(new Pose2d(0, 0, 0)).lineTo(Heading.hold(), new Vector2d(48, 0));
        follower.lockY(30);
        follower.follow(line);
        steps(10);
        assertEquals("a path ignores the locks", 0, robot.y, 0.01);
        assertEquals(Status.FOLLOWING, follower.status());

        follower.drive(0, 0, 0);
        assertEquals(Status.STOPPED, follower.status());
        assertTrue(follower.isFinished());
        steps(150);
        assertEquals("the lock comes back with the sticks", 30, robot.y, 0.5);

        follower.follow(Path.from(follower.pose()).lineTo(Heading.hold(), new Vector2d(48, 0)));
        assertTrue(robot.run(5) > 0);
        assertEquals(Status.ARRIVED, follower.status());

        follower.drive(1, 0, 0);
        steps(10);
        follower.stop();
        steps(1);
        assertArrayEquals(new double[4], follower.wheelPowers(), 0);
        assertEquals(0, follower.targetVelocity().speed(), 0);
        assertEquals("driving does not undo the arrival", Status.ARRIVED, follower.status());
    }

    @Test
    public void theSticksStillWorkWithoutALocalizerAndTheLocksLetGo() {
        follower.lockY(30);
        follower.lockHeading(1);
        robot.y = Double.NaN;
        follower.drive(0.5, 0, 0);
        steps(25);
        assertTrue("x " + robot.x, robot.x > 10);
        assertEquals(0, robot.heading, 0.01);
        robot.y = 0;
        robot.hardestPush = 0;
        steps(5);
        assertTrue("the lock starts gently, pushed for " + robot.hardestPush, robot.hardestPush < 340);
        steps(150);
        assertEquals(30, robot.y, 0.5);
    }

    @Test
    public void sticksThatAreNotNumbersDoNotReachTheMotors() {
        follower.drive(Double.NaN, 0, 0);
        steps(1);
        assertArrayEquals(new double[4], follower.wheelPowers(), 0);
    }
}
