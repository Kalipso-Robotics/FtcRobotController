package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization;

import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.math.Matrix;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Heading;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.time.Clock;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.function.DoubleSupplier;

/**
 * Tracks the robot with dead wheels: two and an IMU, or three or more with or without one.
 *
 * <pre>
 * new DeadWheelLocalizer(
 *         Wheel.forward(5.5, Encoder.of(hardwareMap, "leftFront", 337)),
 *         Wheel.strafe(-6, Encoder.of(hardwareMap, "rightFront", 337)))
 *         .withImu(imu)
 * </pre>
 */
public final class DeadWheelLocalizer extends SensorLocalizer {
    /** An IMU this far off what the wheels say about one update had a bad reading. */
    private static final double MAX_DISAGREEMENT = Math.toRadians(10);
    /** So far above the wheels' weight of 1 that the IMU alone sets the heading. */
    private static final double IMU_WEIGHT = 1e4;

    private final Wheel[] wheels;
    private final Matrix fromWheels;
    private final Matrix fromWheelsAndImu;
    private DoubleSupplier imu;

    private Pose2d tracked = new Pose2d(0, 0, 0);
    private double[] lastRolled;
    private double lastHeading;

    public DeadWheelLocalizer(Wheel... wheels) {
        this(Clock.SYSTEM, wheels);
    }

    DeadWheelLocalizer(Clock clock, Wheel... wheels) {
        super(clock);
        this.wheels = wheels;
        fromWheels = solver(0);
        fromWheelsAndImu = solver(IMU_WEIGHT);
    }

    /** Takes the heading from the hub's IMU. Call imu.initialize() yourself first. */
    public DeadWheelLocalizer withImu(IMU imu) {
        return withImu(() -> {
            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
            // The SDK returns a yaw of 0, stamped with time 0, when it fails to read the IMU.
            return angles.getAcquisitionTime() == 0 ? Double.NaN : angles.getYaw(AngleUnit.RADIANS);
        });
    }

    /**
     * Takes the heading from any gyro, in radians and counterclockwise positive. Return NaN when a
     * reading fails. Three wheels then measure the turn themselves, and also when the IMU suddenly
     * jumps. Two wheels cannot, so the pose waits and the next good reading makes up for it.
     */
    public DeadWheelLocalizer withImu(DoubleSupplier headingRadians) {
        imu = headingRadians;
        return this;
    }

    @Override
    public void update() {
        if (fromWheelsAndImu == null) {
            throw new IllegalStateException("The dead wheels do not measure every direction. "
                    + "Use at least one Wheel.forward and one Wheel.strafe");
        }
        if (fromWheels == null && imu == null) {
            throw new IllegalStateException("The dead wheels do not measure turning. "
                    + "Add withImu(), or another Wheel.forward with a different y");
        }
        double heading = imu == null ? Double.NaN : imu.getAsDouble();
        if (fromWheels == null && Double.isNaN(heading)) return;

        double[] rolled = new double[wheels.length];
        for (int i = 0; i < wheels.length; i++) rolled[i] = wheels[i].encoder.inches();
        if (lastRolled != null) {
            tracked = drive(tracked, motion(rolled, Heading.turn(lastHeading, heading)));
        }
        lastRolled = rolled;
        lastHeading = heading;
        track(tracked);
    }

    /** What the robot did since the last update, in its own frame. */
    private ChassisSpeeds motion(double[] rolled, double imuTurn) {
        double[][] readings = new double[wheels.length + 1][1];
        for (int i = 0; i < wheels.length; i++) readings[i][0] = rolled[i] - lastRolled[i];
        if (fromWheels != null) {
            ChassisSpeeds motion = solve(fromWheels, readings);
            boolean imuAgrees = Math.abs(imuTurn - motion.omega) < MAX_DISAGREEMENT; // false for NaN
            if (!imuAgrees) return motion;
        }
        readings[wheels.length][0] = IMU_WEIGHT * imuTurn;
        return solve(fromWheelsAndImu, readings);
    }

    private static ChassisSpeeds solve(Matrix solver, double[][] readings) {
        Matrix motion = solver.multiply(new Matrix(readings));
        return new ChassisSpeeds(motion.get(0, 0), motion.get(1, 0), motion.get(2, 0));
    }

    /**
     * The least-squares matrix that turns readings into motion, or null if they leave part of it
     * unknown. The readings are one per wheel and then the IMU's.
     */
    private Matrix solver(double imuWeight) {
        double[][] rows = new double[wheels.length + 1][];
        for (int i = 0; i < wheels.length; i++) rows[i] = wheels[i].perMotion;
        rows[wheels.length] = new double[]{0, 0, imuWeight};
        Matrix a = new Matrix(rows);
        try {
            return a.transpose().multiply(a).inverse().multiply(a.transpose());
        } catch (ArithmeticException singular) {
            return null;
        }
    }

    /** Drives a pose along a circular arc, which is the path of a robot that turns while it drives. */
    private static Pose2d drive(Pose2d from, ChassisSpeeds motion) {
        double half = motion.omega / 2;
        double chord = half == 0 ? 1 : Math.sin(half) / half;
        ChassisSpeeds step = motion.robotToField(from.heading + half);
        return new Pose2d(from.x + chord * step.vx, from.y + chord * step.vy, from.heading + step.omega);
    }
}
