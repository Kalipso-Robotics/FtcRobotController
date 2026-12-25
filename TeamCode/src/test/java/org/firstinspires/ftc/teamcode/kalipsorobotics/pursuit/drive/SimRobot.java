package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization.Localizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.time.FakeClock;

/**
 * A mecanum robot whose three axes each obey the motor model, driven by a Follower in tests.
 * Strafe and turn are harder to drive than forward, as on a real robot, so the one set of
 * constants the follower is given is only right for forward.
 */
final class SimRobot implements Localizer, Drivetrain {
    static final double DT = 0.02;
    static final double LEVER_ARM = 10;
    private static final FollowerConfig[] AXES = {
            config(0.6, 0.0965, 0.0203), config(0.9, 0.117, 0.0254), config(0.7, 0.102, 0.0203)};

    /** Right for forward, with Kalipso's measured limits. */
    static FollowerConfig config() {
        return config(AXES[0].kS, AXES[0].kV, AXES[0].kA);
    }

    static FollowerConfig config(double kS, double kV, double kA) {
        FollowerConfig config = new FollowerConfig(kS, kV, kA);
        config.maxSpeed = 79;
        config.maxAccel = 170;
        return config;
    }

    final FakeClock clock = new FakeClock();
    final Follower follower;
    double x;
    double y;
    double heading;
    /** Robot-frame speed of each axis at the wheel rim: forward, left, turn. */
    final double[] rim = new double[3];
    double batteryReading = 12;
    /** The most the motors have pushed the robot along the floor, in in/s^2. */
    double hardestPush;
    double[] powers = new double[4];

    SimRobot(FollowerConfig config) {
        follower = new Follower(this, this, config, clock);
    }

    SimRobot() {
        this(config());
    }

    void step() {
        clock.advanceMillis(DT * 1000);
        follower.periodic();
        ChassisSpeeds volts = kinematics().toChassis(powers).times(12);
        double[] axisVolts = {volts.vx, volts.vy, volts.omega * LEVER_ARM};
        int substeps = 20;
        for (int s = 0; s < substeps; s++) {
            double[] accel = new double[3];
            for (int i = 0; i < 3; i++) {
                double drag = AXES[i].kS * Math.signum(rim[i]);
                if (rim[i] == 0) drag = Math.max(-AXES[i].kS, Math.min(AXES[i].kS, axisVolts[i]));
                double before = rim[i];
                accel[i] = (axisVolts[i] - drag - AXES[i].kV * rim[i]) / AXES[i].kA;
                rim[i] += accel[i] * DT / substeps;
                if (before * rim[i] < 0 && Math.abs(axisVolts[i]) <= AXES[i].kS) rim[i] = 0;
            }
            hardestPush = Math.max(hardestPush, Math.hypot(accel[0], accel[1]));
            ChassisSpeeds velocity = fieldVelocity();
            x += velocity.vx * DT / substeps;
            y += velocity.vy * DT / substeps;
            heading += velocity.omega * DT / substeps;
        }
    }

    /** Steps until the follower is finished. Returns the seconds taken, or -1 after maxSeconds. */
    double run(double maxSeconds) {
        for (double t = DT; t < maxSeconds; t += DT) {
            step();
            if (follower.isFinished()) return t;
        }
        return -1;
    }

    @Override
    public void update() {}

    @Override
    public Pose2d pose() {
        return new Pose2d(x, y, heading);
    }

    @Override
    public ChassisSpeeds fieldVelocity() {
        return new ChassisSpeeds(rim[0], rim[1], rim[2] / LEVER_ARM).robotToField(heading);
    }

    @Override
    public void setPose(Pose2d pose) {
        x = pose.x;
        y = pose.y;
        heading = pose.heading;
    }

    @Override
    public Kinematics kinematics() {
        return new MecanumKinematics(LEVER_ARM, LEVER_ARM);
    }

    @Override
    public double batteryVolts() {
        return batteryReading;
    }

    @Override
    public void setPowers(double[] wheels) {
        powers = wheels.clone();
        for (int i = 0; i < powers.length; i++) powers[i] = Math.max(-1, Math.min(1, powers[i]));
    }
}
