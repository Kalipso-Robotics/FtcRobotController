package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.acmerobotics.dashboard.config.reflection.ReflectionConfig;
import com.acmerobotics.dashboard.config.variable.CustomVariable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.Follower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.sim.KinematicWorld;
import org.firstinspires.ftc.teamcode.kalipsorobotics.sim.SimHardware;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** KalipsoFollower.create() on the simulator's fake motors, with the simulator's model of our robot. */
public class KalipsoFollowerTest {
    private final KinematicWorld world = new KinematicWorld();
    private HardwareMap map;
    private Follower follower;
    private long startNanos;

    @Before
    public void build() {
        map = SimHardware.createHardwareMap(world);
        follower = KalipsoFollower.create(map);
        startNanos = System.nanoTime();
    }

    @After
    public void reset() {
        SharedData.setOdometryWheelIMUPosition(new Position(0, 0, 0));
        SharedData.resetOdometryWheelIMUVelocity();
    }

    private static void put(double x, double y, double theta) {
        SharedData.setOdometryWheelIMUPosition(new Position(x, y, theta));
    }

    private void place(double x, double y, double deg) {
        world.setPose(x, y, Math.toRadians(deg));
        put(x, y, Math.toRadians(deg));
    }

    /** Moves the robot in real time and publishes like the odometry thread. */
    private void loop() throws InterruptedException {
        double x = world.getX(), y = world.getY(), theta = world.getTheta();
        long before = System.nanoTime();
        Thread.sleep(10);
        long now = System.nanoTime();
        world.advanceTo(now - startNanos);
        double ms = (now - before) / 1e6;
        put(world.getX(), world.getY(), world.getTheta());
        SharedData.setOdometryWheelIMUVelocity(new Velocity(
                (world.getX() - x) / ms, (world.getY() - y) / ms, (world.getTheta() - theta) / ms));
    }

    private double[] powers() {
        String[] names = {"fLeft", "fRight", "bLeft", "bRight"};
        double[] p = new double[4];
        for (int i = 0; i < 4; i++) p[i] = map.dcMotor.get(names[i]).getPower();
        return p;
    }

    @Test
    public void drivesTheSimulatedRobotAlongAnAutoPath() throws Exception {
        place(887, 3417.5, 0);
        FollowPathAction action = new FollowPathAction(follower)
                .addPoint(573, 2983, 90).addPoint(720, 1177, 90).addPoint(1191, 487, 90).setTimeoutMs(8000);
        for (int i = 0; i < 800 && !action.updateCheckDone(); i++) loop();
        assertTrue(action.arrived());
        assertEquals(0, new Position(world.getX(), world.getY(), 0).distanceTo(new Position(1191, 487, 0)), 60);
        for (double p : powers()) assertEquals(0, p, 0);
    }

    @Test
    public void setsUpTheMotorsLikeDriveTrain() {
        assertEquals(DcMotor.Direction.REVERSE, map.dcMotor.get("fLeft").getDirection());
        for (String name : new String[]{"fRight", "bLeft", "bRight"}) {
            assertEquals(DcMotor.Direction.FORWARD, map.dcMotor.get(name).getDirection());
        }
        for (DcMotor motor : new DcMotor[]{map.dcMotor.get("fLeft"), map.dcMotor.get("bRight")}) {
            assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, motor.getZeroPowerBehavior());
            assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.getMode());
        }
        for (double[] goal : new double[][]{{1000, 0, 0, 1, 1, 1, 1}, {0, 1000, 0, 1, -1, -1, 1}, {0, 0, 90, 1, -1, 1, -1}}) {
            place(0, 0, 0);
            Follower f = KalipsoFollower.create(map);
            FollowPathAction action = new FollowPathAction(f).addPoint(goal[0], goal[1], goal[2]);
            action.updateCheckDone();
            double[] p = powers();
            for (int i = 0; i < 4; i++) assertEquals(goal[3 + i], Math.signum(p[i]), 0);
            f.stop();
        }
    }

    @Test
    public void theDashboardShowsTheTuningNumbers() {
        CustomVariable all = ReflectionConfig.createVariableFromClass(DriveConstants.class);
        assertTrue(((CustomVariable) all.getVariable("FOLLOWER")).entrySet().size() >= 14);
        assertTrue(((CustomVariable) all.getVariable("DRIVE")).entrySet().size() >= 7);
    }
}
