package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.Follower.Status;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Heading;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Vector2d;

import org.junit.Test;

/** What a team sees through Follower's public methods, on a simulated robot. */
public class FollowerTest {
    private static final Pose2d START = new Pose2d(0, 0, 0);
    private static final Path LINE = Path.from(START).lineTo(Heading.hold(), new Vector2d(48, 0));

    private final SimRobot robot = new SimRobot();
    private final Follower follower = robot.follower;

    private void steps(int count) {
        for (int i = 0; i < count; i++) robot.step();
    }

    private void assertStatus(Status status, boolean busy, boolean finished, boolean holding) {
        assertEquals(status, follower.status());
        assertEquals("isBusy", busy, follower.isBusy());
        assertEquals("isFinished", finished, follower.isFinished());
        assertEquals("isHolding", holding, follower.isHolding());
    }

    private double worstCrossTrackError(Path path) {
        follower.follow(path);
        double worst = 0;
        double completion = 0;
        while (follower.isBusy()) {
            robot.step();
            worst = Math.max(worst, Math.abs(follower.crossTrackError()));
            assertTrue("completion went backward", follower.completion() >= completion);
            completion = follower.completion();
        }
        assertStatus(Status.ARRIVED, false, true, false);
        assertEquals(1, follower.completion(), 0);
        assertEquals(0, follower.distanceRemaining(), 0);
        return worst;
    }

    // Status

    @Test
    public void startsIdleAndLeavesTheMotorsAlone() {
        robot.setPowers(new double[]{0.5, 0.5, 0.5, 0.5});
        steps(25);
        assertStatus(Status.IDLE, false, false, false);
        assertTrue("TeleOp's power still drives the robot", robot.x > 5);
        assertEquals("and the pose still updates", robot.x, follower.pose().x, 2);
        assertTrue(follower.speed() > 10);
    }

    @Test
    public void isBusyFromFollowUntilItArrives() {
        follower.follow(LINE);
        assertStatus(Status.FOLLOWING, true, false, false);
        assertTrue(robot.run(5) > 0);
        assertStatus(Status.ARRIVED, false, true, false);
        assertArrayEquals(new double[4], follower.wheelPowers(), 0);
    }

    @Test
    public void aSecondPathIsNotFinishedBecauseTheFirstWas() {
        follower.follow(LINE);
        robot.run(5);
        follower.follow(Path.from(follower.pose()).lineTo(Heading.hold(), new Vector2d(0, 0)));
        assertStatus(Status.FOLLOWING, true, false, false);
        assertEquals(0, follower.completion(), 0);
        assertEquals(0, follower.elapsedSeconds(), 0);
        assertTrue(robot.run(5) > 0);
        assertEquals(0, robot.x, 2);
    }

    @Test
    public void withoutHoldEndTheRobotIsLeftAloneAfterItArrives() {
        follower.follow(LINE);
        robot.run(5);
        robot.x += 12;
        steps(100);
        assertStatus(Status.ARRIVED, false, true, false);
        assertTrue("left at " + robot.x, robot.x > 58);
    }

    @Test
    public void holdEndComesBackAfterAShoveAndStaysArrived() {
        follower.follow(LINE, true);
        assertTrue(robot.run(5) > 0);
        assertStatus(Status.ARRIVED, false, true, true);
        robot.x += 8;
        robot.y -= 6;
        robot.heading += 0.6;
        for (int i = 0; i < 150; i++) {
            robot.step();
            assertStatus(Status.ARRIVED, false, true, true);
        }
        assertTrue("" + robot.pose(), robot.pose().distanceTo(new Pose2d(48, 0, 0)) < 0.6);
        assertEquals(0, robot.heading, Math.toRadians(2));

        follower.stop();
        assertStatus(Status.ARRIVED, false, true, false);
    }

    @Test
    public void holdDrivesToAPoseAndHasNoTimeLimit() {
        follower.hold(new Pose2d(4, 2, 0.3));
        steps(1000);
        assertStatus(Status.ARRIVED, false, true, true);
        assertTrue("" + robot.pose(), robot.pose().distanceTo(new Pose2d(4, 2, 0)) < 0.6);
        assertEquals(0.3, robot.heading, Math.toRadians(2));
    }

    @Test
    public void timingOutStopsTheMotorsAndIsNotAnArrival() {
        follower.follow(LINE, true, 0.5);
        steps(24);
        assertStatus(Status.FOLLOWING, true, false, false);
        steps(3);
        assertStatus(Status.TIMED_OUT, false, true, false);
        assertArrayEquals(new double[4], follower.wheelPowers(), 0);
        double elapsed = follower.elapsedSeconds();
        steps(10);
        assertEquals("the timer stops too", elapsed, follower.elapsedSeconds(), 0);
        assertStatus(Status.TIMED_OUT, false, true, false);
    }

    @Test
    public void stoppingMidPathIsStoppedAndStoppingWhenIdleStaysIdle() {
        follower.stop();
        assertStatus(Status.IDLE, false, false, false);
        follower.follow(LINE);
        steps(10);
        follower.stop();
        assertStatus(Status.STOPPED, false, true, false);
        assertArrayEquals(new double[4], follower.wheelPowers(), 0);
        steps(10);
        assertStatus(Status.STOPPED, false, true, false);
    }

    @Test
    public void anEmptyPathHoldsItsStart() {
        follower.follow(Path.from(START));
        steps(1);
        assertStatus(Status.ARRIVED, false, true, false);
    }

    @Test
    public void aBadReadingStopsTheMotorsUntilTheNextGoodOne() {
        follower.follow(LINE);
        steps(20);
        double y = robot.y;
        robot.y = Double.NaN;
        steps(1);
        assertArrayEquals(new double[4], follower.wheelPowers(), 0);
        assertEquals("the last good pose stays", y, follower.pose().y, 0.5);
        robot.y = y;
        assertTrue(robot.run(5) > 0);
        assertStatus(Status.ARRIVED, false, true, false);
        assertFalse(Double.isNaN(follower.acceleration().speed()));
    }

    @Test
    public void aDeadLocalizerTimesOut() {
        follower.follow(LINE, true, 0.5);
        robot.y = Double.NaN;
        steps(30);
        assertStatus(Status.TIMED_OUT, false, true, false);
        assertArrayEquals(new double[4], follower.wheelPowers(), 0);
    }

    @Test
    public void aPauseBeforeAPathDoesNotMakeItStartFaster() {
        steps(1);
        robot.clock.advanceMillis(2000);
        follower.follow(LINE);
        steps(1);
        double afterPause = follower.targetVelocity().speed();

        SimRobot fresh = new SimRobot();
        fresh.follower.follow(LINE);
        fresh.step();
        assertEquals(fresh.follower.targetVelocity().speed(), afterPause, 1e-9);
        assertTrue("the first loop already asks for some speed", afterPause > 0);
        assertTrue("the pause still shows", follower.loopSeconds() > 2);
    }

    @Test
    public void aPathSetLongBeforeTheRobotStartsStillRuns() {
        follower.follow(LINE);
        robot.clock.advanceMillis(20_000);
        steps(1);
        assertStatus(Status.FOLLOWING, true, false, false);
        assertEquals(0, follower.elapsedSeconds(), 0);
    }

    @Test
    public void aBadFirstReadingOrPoseDoesNotSpoilTheOnesAfterIt() {
        robot.x = Double.NaN;
        Follower late = new Follower(robot, robot, SimRobot.config(), robot.clock);
        late.follow(LINE);
        robot.clock.advanceMillis(20);
        late.periodic();
        robot.x = 0;
        late.setPose(new Pose2d(Double.NaN, 0, 0));
        assertEquals("a pose that is not a number is ignored", 0, robot.x, 0);
        robot.clock.advanceMillis(20);
        late.periodic();
        assertTrue("power " + late.wheelPowers()[0], late.wheelPowers()[0] > 0);
    }

    @Test
    public void theRobotStartsGentlyAfterASecondOfBadReadings() {
        follower.follow(LINE);
        steps(20);
        robot.y = Double.NaN;
        steps(50);
        robot.y = 0;
        robot.hardestPush = 0;
        steps(5);
        assertTrue("pushed for " + robot.hardestPush, robot.hardestPush < 2 * 170);
    }

    @Test
    public void aDeadLocalizerNeverArrives() {
        follower.hold(follower.pose());
        robot.y = Double.NaN;
        steps(10);
        assertStatus(Status.FOLLOWING, true, false, false);
    }

    @Test
    public void aNullPathLeavesTheOldOneRunning() {
        follower.follow(LINE);
        try {
            follower.follow(null);
            fail();
        } catch (NullPointerException e) {
            assertEquals("path", e.getMessage());
        }
        assertEquals(LINE, follower.path());
        assertTrue(robot.run(5) > 0);
    }

    // Config and battery

    @Test
    public void aBadConfigValueIsNamed() {
        FollowerConfig config = SimRobot.config();
        SimRobot robot = new SimRobot(config);
        config.maxSpeed = -30;
        try {
            robot.follower.follow(LINE);
            fail();
        } catch (IllegalArgumentException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("maxSpeed"));
        }
    }

    @Test
    public void aBadConfigValueWhileDrivingStopsTheMotorsUntilItIsFixed() {
        FollowerConfig config = SimRobot.config();
        SimRobot robot = new SimRobot(config);
        robot.follower.follow(LINE);
        for (int i = 0; i < 20; i++) robot.step();
        config.maxAccel = 0;
        robot.step();
        assertArrayEquals(new double[4], robot.follower.wheelPowers(), 0);
        config.maxAccel = 170;
        assertTrue(robot.run(5) > 0);
        assertEquals(Status.ARRIVED, robot.follower.status());
    }

    @Test
    public void aBatteryReadingThatCannotBeTrueIsIgnored() {
        for (double reading : new double[]{0, 1, Double.NaN}) {
            SimRobot robot = new SimRobot();
            robot.batteryReading = reading;
            robot.follower.follow(LINE);
            assertTrue("battery " + reading, robot.run(5) > 0);
            assertEquals(12, robot.follower.batteryVolts(), 0);
        }
    }

    // State

    @Test
    public void motionMatchesTheRobot() {
        follower.follow(Path.from(START).bezierTo(Heading.linearTo(2),
                new Vector2d(24, 0), new Vector2d(48, 12), new Vector2d(48, 48)));
        ChassisSpeeds before = robot.fieldVelocity();
        for (int i = 0; i < 40; i++) {
            before = robot.fieldVelocity();
            robot.step();
        }
        // The follower read the robot at the start of the last step.
        assertEquals(before.vx, follower.velocity().vx, 1e-9);
        assertEquals(before.vy, follower.velocity().vy, 1e-9);
        assertEquals(before.omega, follower.angularVelocity(), 1e-9);
        assertEquals(before.speed(), follower.speed(), 1e-9);
        assertEquals(before.speed(), follower.robotVelocity().speed(), 1e-9);
        assertEquals(SimRobot.DT, follower.loopSeconds(), 1e-9);
        assertEquals("the timer starts with the first loop", 39 * SimRobot.DT, follower.elapsedSeconds(), 1e-9);
    }

    @Test
    public void accelerationSettlesOnTheTrueValue() {
        for (int i = 0; i < 50; i++) {
            robot.rim[0] = 60 * i * SimRobot.DT;
            robot.rim[2] = SimRobot.LEVER_ARM * 2 * i * SimRobot.DT;
            robot.heading = Math.PI / 2;
            robot.clock.advanceMillis(SimRobot.DT * 1000);
            follower.periodic();
        }
        assertEquals("facing +y, so forward is +y", 60, follower.acceleration().vy, 1);
        assertEquals(60, follower.robotAcceleration().vx, 1);
        assertEquals(0, follower.robotAcceleration().vy, 1);
        assertEquals(2, follower.angularAcceleration(), 0.1);
    }

    @Test
    public void setPoseIsVisibleAtOnceAndIsNotMotion() {
        follower.follow(LINE);
        steps(15);
        follower.setPose(new Pose2d(100, 50, 1));
        assertEquals(100, follower.pose().x, 0);
        assertEquals(0, follower.acceleration().speed(), 0);
        steps(1);
        assertEquals("the first reading after a reset has nothing to compare with",
                0, follower.acceleration().speed(), 0);
    }

    @Test
    public void errorsAreSignedLeftAndCounterclockwise() {
        follower.follow(LINE);
        robot.x = 20;
        robot.y = 3;
        robot.heading = -0.2;
        steps(1);
        assertEquals(3, follower.crossTrackError(), 1e-9);
        assertEquals(0.2, follower.headingError(), 1e-9);
        assertEquals(20, follower.closestPose().x, 0.51);
        assertEquals(26, follower.lookaheadPose().x, 1);
        assertEquals(20, follower.distanceDriven(), 0.51);
        assertEquals(28, follower.distanceRemaining(), 0.51);
        assertEquals(20 / 48.0, follower.completion(), 0.02);
        assertEquals("a straight line is planned at full speed in the middle", 79, follower.plannedSpeed(), 1e-9);
        assertEquals(Math.hypot(28, 3), follower.distanceToEnd(), 1e-9);
    }

    @Test
    public void headingErrorStaysTrueAfterThePathIsFinished() {
        follower.follow(LINE);
        robot.run(5);
        robot.heading = -1.5;
        steps(1);
        assertEquals(1.5, follower.headingError(), 1e-9);
    }

    @Test
    public void segmentCountsTheCallsThatBuiltThePath() {
        follower.follow(LINE.turnTo(Math.PI / 2).lineTo(Heading.hold(), new Vector2d(48, 40)));
        int last = 0;
        StringBuilder seen = new StringBuilder("0");
        while (follower.isBusy()) {
            robot.step();
            if (follower.segment() != last) seen.append(last = follower.segment());
        }
        assertEquals("012", seen.toString());
    }

    @Test
    public void onLoopRunsOncePerPeriodicWithFreshState() {
        int[] runs = {0};
        double[] seenX = {0};
        follower.onLoop(f -> {
            runs[0]++;
            seenX[0] = f.pose().x;
        });
        robot.x = 7;
        steps(1);
        follower.periodic();
        assertEquals("a second call in the same millisecond does nothing", 1, runs[0]);
        assertEquals(7, seenX[0], 0);
    }

    @Test
    public void gettersWorkBeforeAnyPath() {
        steps(1);
        assertEquals(0, follower.crossTrackError(), 0);
        assertEquals(0, follower.headingError(), 0);
        assertEquals(0, follower.distanceToEnd(), 0);
        assertEquals(0, follower.targetVelocity().speed(), 0);
        assertEquals(0, follower.completion(), 0);
        assertEquals(0, follower.curvature(), 0);
        assertEquals(12, follower.batteryVolts(), 0);
        assertFalse(follower.path() == null || follower.lookaheadPose() == null);
    }

    // Curved paths

    @Test
    public void followsAnSCurveWithTangentHeading() {
        double worst = worstCrossTrackError(Path.from(START).bezierTo(Heading.tangent(),
                new Vector2d(30, 0), new Vector2d(30, 40), new Vector2d(60, 40)));
        assertTrue("worst " + worst, worst < 1.2);
        assertEquals(0, robot.heading, Math.toRadians(5));
    }

    @Test
    public void followsAPathThatCrossesItself() {
        double worst = worstCrossTrackError(Path.from(START).then(
                t -> new Vector2d(60 * t, 0).plus(loop(t)), Heading.hold()));
        assertTrue("worst " + worst, worst < 1.2);
        assertEquals(60, robot.x, 2);
    }

    /** One counterclockwise circle of 20 in radius that starts and ends at the origin. */
    private static Vector2d loop(double t) {
        double angle = 2 * Math.PI * t;
        return new Vector2d(20 * Math.sin(angle), 20 - 20 * Math.cos(angle));
    }

    @Test
    public void tangentHeadingStaysOnThePathThroughACurvedEnding() {
        follower.follow(Path.from(START).then(
                t -> new Vector2d(12 * Math.sin(t * Math.PI / 2), 12 - 12 * Math.cos(t * Math.PI / 2)),
                Heading.tangent()));
        double worst = 0;
        while (follower.isBusy()) {
            robot.step();
            if (follower.isBusy()) {
                worst = Math.max(worst, Math.abs(Heading.turn(robot.heading, follower.closestPose().heading)));
            }
        }
        assertTrue("worst " + Math.toDegrees(worst), worst < Math.toRadians(8));
        assertEquals(Math.PI / 2, robot.heading, Math.toRadians(5));
    }
}
