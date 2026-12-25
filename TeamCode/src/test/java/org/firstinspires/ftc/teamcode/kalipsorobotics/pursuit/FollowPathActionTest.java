package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.Drivetrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.Follower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.FollowerConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.Kinematics;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.MecanumKinematics;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Heading;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Vector2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.time.FakeClock;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.junit.After;
import org.junit.Test;

public class FollowPathActionTest {
    private static final double DT = 0.02;

    /** Each wheel obeys the motor model exactly. Publishes its motion on SharedData like odometry does. */
    private static final class Robot implements Drivetrain {
        final Kinematics kinematics = new MecanumKinematics(9.15, 10.39);
        final FakeClock clock = new FakeClock();
        final double[] rim = new double[4];
        double[] powers = new double[4];

        @Override
        public Kinematics kinematics() {
            return kinematics;
        }

        @Override
        public void setPowers(double[] wheels) {
            powers = wheels;
        }

        @Override
        public double batteryVolts() {
            return 12;
        }

        void move() {
            clock.advanceMillis(DT * 1000);
            Pose2d pose = KalipsoFrame.toPedro(SharedData.getOdometryWheelIMUPosition());
            FollowerConfig c = DriveConstants.FOLLOWER;
            for (int i = 0; i < 4; i++) {
                double friction = c.kS * Math.max(-1, Math.min(1, rim[i] / c.frictionFadeSpeed));
                rim[i] += (powers[i] * batteryVolts() - friction - c.kV * rim[i]) / c.kA * DT;
            }
            ChassisSpeeds field = kinematics.toChassis(rim).robotToField(pose.heading);
            put(KalipsoFrame.toKalipso(new Pose2d(pose.x + field.vx * DT, pose.y + field.vy * DT, pose.heading + field.omega * DT)));
            ChassisSpeeds mm = KalipsoFrame.velocityToKalipso(field);
            SharedData.setOdometryWheelIMUVelocity(new Velocity(mm.vx / 1000, mm.vy / 1000, mm.omega / 1000));
        }
    }

    private final Robot robot = new Robot();
    private final Follower follower = new Follower(new OdometryLocalizer(), robot, DriveConstants.FOLLOWER, robot.clock);

    private static void put(Position position) {
        SharedData.setOdometryWheelIMUPosition(position);
    }

    private void run(FollowPathAction action, double seconds) {
        for (double t = 0; t < seconds && !action.updateCheckDone(); t += DT) robot.move();
    }

    @After
    public void resetSharedData() {
        put(new Position(0, 0, 0));
        SharedData.resetOdometryWheelIMUVelocity();
    }

    @Test
    public void drivesToAPoseInOurFrame() {
        put(new Position(787, 3417.5, Math.PI));
        FollowPathAction action = new FollowPathAction(follower).addPoint(240, 3378, 0);
        run(action, 10);

        assertTrue(action.getIsDone());
        assertTrue(action.arrived());
        Position end = SharedData.getOdometryWheelIMUPosition();
        assertEquals(0, end.distanceTo(new Position(240, 3378, 0)), 50);
        assertEquals(0, Math.toDegrees(Math.sin(end.getTheta())), 5);
        assertArrayEquals(new double[4], robot.powers, 0);
    }

    @Test
    public void startsFromTheRobotUnlessItIsAlreadyAtTheFirstPoint() {
        put(new Position(100, 0, 0));
        new FollowPathAction(follower).addPoint(0, 0, 0).addPoint(1000, 0, 0).updateCheckDone();
        assertEquals(100, KalipsoFrame.toKalipso(follower.path().start()).getX(), 1e-6);

        put(new Position(40, 0, 0));
        new FollowPathAction(follower).addPoint(0, 0, 0).addPoint(1000, 0, 0).updateCheckDone();
        assertEquals(0, KalipsoFrame.toKalipso(follower.path().start()).getX(), 1e-6);
        assertEquals(1, follower.path().segments().size());
    }

    @Test
    public void setPathGetsTheRobotsPoseAsItIsWhenTheActionStarts() {
        FollowPathAction action = new FollowPathAction(follower).setPath(pose ->
                Path.from(pose).splineTo(Heading.tangent(), new Vector2d(pose.x + 24, pose.y + 24)));
        put(new Position(1000, 2000, 1));
        action.updateCheckDone();

        Position start = KalipsoFrame.toKalipso(follower.path().start());
        assertEquals(1000, start.getX(), 1e-6);
        assertEquals(2000, start.getY(), 1e-6);
        assertEquals(1, start.getTheta(), 1e-9);
        run(action, 10);
        assertTrue(action.arrived());
    }

    @Test
    public void waitsForAPoseInsteadOfEndingTheAuto() {
        FollowPathAction action = new FollowPathAction(follower).addPoint(1000, 0, 0);
        for (Position bad : new Position[]{new Position(Double.NaN, 0, 0), new Position(0, 0, Double.NaN)}) {
            put(bad);
            action.updateCheckDone();
            assertFalse(action.getIsDone());
            assertArrayEquals(new double[4], robot.powers, 0);
        }
        put(new Position(200, 0, 0));
        run(action, 10);
        assertTrue(action.arrived());
        assertEquals(200, KalipsoFrame.toKalipso(follower.path().start()).getX(), 1e-6);
    }

    @Test
    public void aTimeoutStopsTheMotorsAndIsNotAnArrival() {
        FollowPathAction action = new FollowPathAction(follower).setTimeoutMs(300).addPoint(1500, 0, 0);
        run(action, 5);

        assertTrue(action.getIsDone());
        assertFalse(action.arrived());
        assertEquals(0.3, follower.elapsedSeconds(), 2 * DT);
        assertArrayEquals(new double[4], robot.powers, 0);
    }

    @Test
    public void holdEndComesBackAfterAShoveWhileTheOpModeCallsPeriodic() {
        FollowPathAction action = new FollowPathAction(follower).addPoint(600, 0, 0).setHoldEnd(true);
        run(action, 5);
        assertTrue(action.arrived());

        put(new Position(800, -150, 0.6));
        for (int i = 0; i < 150; i++) {
            follower.periodic();
            robot.move();
        }
        assertEquals(0, SharedData.getOdometryWheelIMUPosition().distanceTo(new Position(600, 0, 0)), 15);
    }

    /** The Auto_Pursuit lines are read and searched, so their format, units and signs stay as they were. */
    @Test
    public void theLoopLineIsInMmWithOurSigns() {
        put(new Position(1000, 2000, Math.toRadians(90)));
        SharedData.setOdometryWheelIMUVelocity(new Velocity(0.1, 0.25, 0.0005));
        new FollowPathAction(follower).addPoint(1000, 3000, 90).updateCheckDone();

        // Facing +y and moving along +y is forward. Moving along +x is then to the robot's left, negative vy.
        ChassisSpeeds target = KalipsoFrame.velocityToKalipso(follower.targetVelocity());
        assertTrue("forward " + target.vx, target.vx > 0);
        assertEquals(String.format("x=1000.0 y=2000.0 headingDeg=90.0 vx=%.0f vy=%.0f omega=%.2f errVx=%.0f errVy=%.0f errOmega=%.2f",
                target.vx, target.vy, target.omega, target.vx - 250, target.vy + 100, target.omega - 0.5), KalipsoFollower.describe(follower));
    }

    @Test(expected = UnsupportedOperationException.class)
    public void onlyOdometrySetsThePose() {
        follower.setPose(new Pose2d(0, 0, 0));
    }
}
