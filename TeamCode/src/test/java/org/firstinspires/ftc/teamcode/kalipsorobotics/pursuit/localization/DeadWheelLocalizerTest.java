package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization;

import static org.junit.Assert.assertEquals;

import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.junit.Test;

import java.lang.reflect.Proxy;

public class DeadWheelLocalizerTest {
    private static final double LOOP_MS = 10;
    private static final ChassisSpeeds ARC = new ChassisSpeeds(40, 12, 1.5);
    private static final ChassisSpeeds SPIN = new ChassisSpeeds(0, 0, 6);

    private final RollingRobot robot = new RollingRobot();
    /** Added to the robot's true heading. A gyro starts anywhere, and stays within half a turn. */
    private double imuError = 0.4;

    private double imu() {
        return Math.IEEEremainder(robot.pose.heading + imuError, 2 * Math.PI);
    }

    private DeadWheelLocalizer twoAndImu() {
        return new DeadWheelLocalizer(robot.clock, robot.forward(5.5), robot.strafe(-6)).withImu(this::imu);
    }

    private DeadWheelLocalizer three() {
        return new DeadWheelLocalizer(robot.clock, robot.forward(5.5), robot.forward(-5), robot.strafe(-6));
    }

    private DeadWheelLocalizer[] layouts() {
        return new DeadWheelLocalizer[]{twoAndImu(), three(), three().withImu(this::imu),
                new DeadWheelLocalizer(robot.clock,
                        robot.wheel(4, 4, 0.8), robot.wheel(-5, 3, 2.5), robot.wheel(0, -6, -0.6))};
    }

    private static void assertPose(Pose2d expected, Pose2d actual, double tolerance) {
        assertEquals(expected.x, actual.x, tolerance);
        assertEquals(expected.y, actual.y, tolerance);
        assertEquals(expected.heading, actual.heading, tolerance);
    }

    @Test
    public void everyLayoutFollowsAnSThatEndsWithASpin() {
        DeadWheelLocalizer[] layouts = layouts();
        for (DeadWheelLocalizer localizer : layouts) localizer.update();
        for (ChassisSpeeds speeds : new ChassisSpeeds[]{ARC, new ChassisSpeeds(40, -12, -1.5), SPIN}) {
            for (int i = 0; i < 100; i++) {
                robot.move(speeds, LOOP_MS);
                for (DeadWheelLocalizer localizer : layouts) localizer.update();
            }
            for (DeadWheelLocalizer localizer : layouts) assertPose(robot.pose, localizer.pose(), 1e-3);
        }
        assertEquals(6, robot.pose.heading, 1e-6);
    }

    @Test
    public void aQuarterCircleInOneUpdateIsExact() {
        for (DeadWheelLocalizer localizer : new DeadWheelLocalizer[]{twoAndImu(), three()}) {
            localizer.setPose(robot.pose);
            localizer.update();
            robot.move(new ChassisSpeeds(40, 0, Math.PI / 2), 1000);
            localizer.update();
            assertPose(robot.pose, localizer.pose(), 1e-3);
        }
    }

    @Test
    public void spinningInPlaceDoesNotMoveTheRobot() {
        for (DeadWheelLocalizer localizer : layouts()) {
            localizer.update();
            robot.drive(localizer, SPIN, 200, LOOP_MS);
            assertEquals(0, localizer.pose().x, 1e-3);
            assertEquals(0, localizer.pose().y, 1e-3);
        }
    }

    @Test
    public void theImuSetsTheHeadingWhenAWheelSlips() {
        double[] slip = {0};
        Wheel left = robot.forward(5.5);
        DeadWheelLocalizer localizer = new DeadWheelLocalizer(robot.clock,
                Wheel.forward(5.5, () -> left.encoder.inches() + slip[0]), robot.forward(-5), robot.strafe(-6))
                .withImu(this::imu);
        localizer.update();
        for (int i = 0; i < 100; i++) {
            slip[0] += 0.02;
            robot.drive(localizer, ARC, 1, LOOP_MS);
        }
        assertEquals(robot.pose.heading, localizer.pose().heading, 1e-4);
    }

    @Test
    public void threeWheelsCoverForABadImuReading() {
        for (double error : new double[]{Double.NaN, 2}) {
            DeadWheelLocalizer localizer = three().withImu(this::imu);
            localizer.setPose(robot.pose);
            localizer.update();
            robot.drive(localizer, ARC, 20, LOOP_MS);
            imuError = error;
            robot.drive(localizer, ARC, 1, LOOP_MS);
            assertPose(robot.pose, localizer.pose(), 1e-3);
            imuError = 0.4;
            robot.drive(localizer, ARC, 20, LOOP_MS);
            assertPose(robot.pose, localizer.pose(), 1e-3);
        }
    }

    @Test
    public void threeWheelsKeepTheirHeadingWhenTheImuRestartsElsewhere() {
        DeadWheelLocalizer localizer = three().withImu(this::imu);
        localizer.update();
        robot.drive(localizer, ARC, 20, LOOP_MS);
        imuError = -1;
        robot.drive(localizer, ARC, 20, LOOP_MS);
        assertPose(robot.pose, localizer.pose(), 1e-3);
    }

    @Test
    public void twoWheelsWaitForTheImuAndThenCatchUp() {
        DeadWheelLocalizer localizer = twoAndImu();
        imuError = Double.NaN;
        localizer.update();
        imuError = 0.4;
        localizer.update();
        robot.drive(localizer, ARC, 20, LOOP_MS);
        Pose2d before = localizer.pose();
        ChassisSpeeds velocity = localizer.fieldVelocity();
        imuError = Double.NaN;
        robot.drive(localizer, ARC, 5, LOOP_MS);
        assertPose(before, localizer.pose(), 0);
        assertEquals(velocity.speed(), localizer.fieldVelocity().speed(), 0);
        imuError = 0.4;
        robot.drive(localizer, ARC, 1, LOOP_MS);
        assertPose(robot.pose, localizer.pose(), 1e-3);
    }

    @Test
    public void aFailedSdkImuReadingDoesNotTurnTheRobot() {
        long[] acquired = {1};
        IMU imu = (IMU) Proxy.newProxyInstance(IMU.class.getClassLoader(), new Class<?>[]{IMU.class},
                (proxy, method, args) -> new YawPitchRollAngles(
                        AngleUnit.RADIANS, acquired[0] == 0 ? 0 : imu(), 0, 0, acquired[0]));
        DeadWheelLocalizer localizer =
                new DeadWheelLocalizer(robot.clock, robot.forward(5.5), robot.strafe(-6)).withImu(imu);
        localizer.update();
        robot.drive(localizer, ARC, 20, LOOP_MS);
        double heading = localizer.pose().heading;
        acquired[0] = 0;
        robot.drive(localizer, ARC, 1, LOOP_MS);
        assertEquals(heading, localizer.pose().heading, 0);
        acquired[0] = 1;
        robot.drive(localizer, ARC, 1, LOOP_MS);
        assertPose(robot.pose, localizer.pose(), 1e-3);
    }

    /** Puts the robot somewhere else on the field without the wheels or the gyro noticing. */
    private void carryTo(Pose2d pose) {
        imuError += robot.pose.heading - pose.heading;
        robot.pose = pose;
    }

    @Test
    public void setPoseMovesTheRobotMidRun() {
        for (DeadWheelLocalizer localizer : layouts()) {
            localizer.update();
            robot.drive(localizer, ARC, 50, LOOP_MS);
            carryTo(new Pose2d(100, 20, robot.pose.heading + 2));
            localizer.setPose(robot.pose);
            assertPose(robot.pose, localizer.pose(), 0);
            assertEquals(ARC.robotToField(robot.pose.heading).vx, localizer.fieldVelocity().vx, 3);
            robot.drive(localizer, ARC, 50, LOOP_MS);
            assertPose(robot.pose, localizer.pose(), 1e-3);
        }
    }

    @Test
    public void setPoseEveryLoopLosesNoMotion() {
        DeadWheelLocalizer localizer = twoAndImu();
        localizer.update();
        for (int i = 0; i < 100; i++) {
            robot.move(ARC, LOOP_MS / 2);
            localizer.update();
            robot.move(ARC, LOOP_MS / 2);
            localizer.setPose(localizer.pose());
        }
        localizer.update();
        assertPose(robot.pose, localizer.pose(), 1e-3);
    }

    @Test
    public void setPoseAfterAPauseIgnoresHowTheRobotGotThere() {
        DeadWheelLocalizer localizer = three();
        localizer.update();
        robot.drive(localizer, ARC, 20, LOOP_MS);
        robot.move(ARC, 2000);
        localizer.setPose(robot.pose);
        localizer.update();
        assertPose(robot.pose, localizer.pose(), 0);
        assertEquals(0, localizer.fieldVelocity().speed(), 0);
        robot.drive(localizer, ARC, 20, LOOP_MS);
        assertPose(robot.pose, localizer.pose(), 1e-3);
    }

    @Test(expected = IllegalStateException.class)
    public void twoParallelWheelsAreNotEnough() {
        new DeadWheelLocalizer(robot.forward(5), robot.forward(-5)).withImu(this::imu).update();
    }

    @Test(expected = IllegalStateException.class)
    public void twoWheelsNeedAnImu() {
        new DeadWheelLocalizer(robot.forward(5), robot.strafe(-6)).update();
    }

    @Test(expected = IllegalStateException.class)
    public void aThirdWheelInTheSameLineDoesNotMeasureTurning() {
        new DeadWheelLocalizer(robot.forward(5), robot.forward(5), robot.strafe(-6)).update();
    }

    /** A goBILDA swingarm pod only counts whole ticks. */
    private static Encoder ticks(Wheel wheel) {
        return () -> Math.floor(wheel.encoder.inches() * 337) / 337;
    }

    @Test
    public void wholeTicksBarelyDisturbTheVelocity() {
        for (double loopMillis : new double[]{5, 20}) {
            DeadWheelLocalizer localizer = new DeadWheelLocalizer(robot.clock,
                    Wheel.forward(5.5, ticks(robot.forward(5.5))), Wheel.forward(-5, ticks(robot.forward(-5))),
                    Wheel.strafe(-6, ticks(robot.strafe(-6))));
            localizer.setPose(robot.pose);
            localizer.update();
            ChassisSpeeds straight = new ChassisSpeeds(31.7, -8.3, 0);
            robot.drive(localizer, straight, 60, loopMillis);
            for (int i = 0; i < 100; i++) {
                robot.drive(localizer, straight, 1, loopMillis);
                ChassisSpeeds error = localizer.fieldVelocity().minus(robot.fieldVelocity());
                assertEquals(0, error.speed(), 0.3);
                assertEquals(0, error.omega, 0.04);
            }
        }
    }

    @Test
    public void velocityLagsByAboutFifteenMilliseconds() {
        for (double loopMillis : new double[]{5, 20}) {
            DeadWheelLocalizer localizer = twoAndImu();
            localizer.setPose(robot.pose);
            localizer.update();
            robot.drive(localizer, ARC, (int) (300 / loopMillis), loopMillis);
            ChassisSpeeds late = ARC.robotToField(robot.pose.heading - ARC.omega * (15 + loopMillis / 2) / 1000);
            assertEquals(late.vx, localizer.fieldVelocity().vx, 0.1);
            assertEquals(late.vy, localizer.fieldVelocity().vy, 0.1);
            assertEquals(ARC.omega, localizer.fieldVelocity().omega, 0.01);
        }
    }
}
