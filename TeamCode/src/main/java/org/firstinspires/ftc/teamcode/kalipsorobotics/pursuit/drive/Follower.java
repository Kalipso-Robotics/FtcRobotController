package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization.Localizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Heading;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.time.Clock;

import java.util.List;
import java.util.Objects;
import java.util.function.Consumer;

/**
 * Drives the robot along a {@link Path}. Call {@link #follow} once, then {@link #periodic} every
 * loop until {@link #isFinished}.
 *
 * <p>periodic() reads the sensors and stores everything the getters return, so all getters describe
 * the same moment and cost nothing to call. Before the first follow() or drive() it only updates the
 * robot's motion and leaves the motors alone.
 *
 * <p>In TeleOp call {@link #drive} or {@link #driveFieldCentric} every loop instead of follow().
 * {@link #lockX}, {@link #lockY} and {@link #lockHeading} take an axis away from the sticks.
 *
 * <p>Distances are in inches, angles in radians and times in seconds. {@link Pose2d} describes the
 * coordinates.
 */
public final class Follower {
    public enum Status {
        /** Nothing has been followed yet. */
        IDLE,
        FOLLOWING,
        /** Reached the end pose. It stays ARRIVED while the end pose is held. */
        ARRIVED,
        /** Ran out of time before arriving. The motors are stopped. */
        TIMED_OUT,
        /** stop() was called, or the sticks took over, before arriving. */
        STOPPED
    }

    private enum Mode {OFF, PATH, STICKS}

    private static final double FIRST_LOOP_S = 0.02;
    private static final double MIN_LOOP_S = 0.001;
    private static final double MAX_CONTROL_STEP_S = 0.1;
    private static final double ACCELERATION_FILTER_S = 0.1;
    /** A lower reading is a failed one, because no battery that low could still drive the robot. */
    private static final double LOWEST_REAL_VOLTS = 6;

    private final Localizer localizer;
    private final Drivetrain drivetrain;
    private final FollowerConfig config;
    private final Clock clock;
    private final Kinematics kinematics;
    private final DriveFeedforward feedforward;
    private final TeleOpDrive teleOp;
    private Consumer<Follower> onLoop = follower -> {};

    private Mode mode = Mode.OFF;
    private Status status = Status.IDLE;
    private Path path;
    private PurePursuitController controller;
    private boolean holdEnd;
    private double timeoutSeconds;
    private double length;
    private Long startNanos;
    private Long lastNanos;

    private Pose2d pose = new Pose2d(0, 0, 0);
    private ChassisSpeeds velocity = ChassisSpeeds.ZERO;
    private ChassisSpeeds acceleration = ChassisSpeeds.ZERO;
    private boolean velocityIsFresh;
    private ChassisSpeeds targetVelocity = ChassisSpeeds.ZERO;
    private ChassisSpeeds targetAcceleration = ChassisSpeeds.ZERO;
    private double[] wheelPowers = new double[4];
    private double batteryVolts;
    private double loopSeconds;
    private double elapsedSeconds;

    public Follower(Localizer localizer, Drivetrain drivetrain, FollowerConfig config) {
        this(localizer, drivetrain, config, Clock.SYSTEM);
    }

    public Follower(Localizer localizer, Drivetrain drivetrain, FollowerConfig config, Clock clock) {
        this.localizer = localizer;
        this.drivetrain = drivetrain;
        this.config = config;
        this.clock = clock;
        kinematics = drivetrain.kinematics();
        feedforward = new DriveFeedforward(config, kinematics);
        teleOp = new TeleOpDrive(config, feedforward);
        if (isFinite(localizer.pose())) pose = localizer.pose();
        follow(Path.from(pose), false);
        status = Status.IDLE;
        mode = Mode.OFF;
    }

    /** Follows a path, then stops the motors. */
    public void follow(Path path) {
        follow(path, false);
    }

    /** With holdEnd the robot keeps correcting at the end pose after it arrives, until stop(). */
    public void follow(Path path, boolean holdEnd) {
        follow(path, holdEnd, config.timeoutSeconds);
    }

    /**
     * The time starts at the first periodic(), so a path may be set during init. It throws if the
     * config has a value it cannot drive with.
     */
    public void follow(Path path, boolean holdEnd, double timeoutSeconds) {
        Objects.requireNonNull(path, "path");
        config.check();
        this.path = path;
        this.holdEnd = holdEnd;
        this.timeoutSeconds = timeoutSeconds;
        List<List<PathPoint>> legs = Profile.legs(path, config, feedforward);
        length = Profile.endOf(legs);
        controller = new PurePursuitController(legs, config, feedforward);
        startNanos = null;
        elapsedSeconds = 0;
        status = Status.FOLLOWING;
        mode = Mode.PATH;
    }

    /** Drives to a pose in a straight line and stays there until stop(), however long it takes. */
    public void hold(Pose2d pose) {
        follow(Path.from(pose), true, Double.POSITIVE_INFINITY);
    }

    /** Stops the motors and drops the path or the sticks. */
    public void stop() {
        if (status == Status.FOLLOWING) status = Status.STOPPED;
        mode = Mode.OFF;
        stopMotors();
    }

    /**
     * Drives with the sticks, each from -1 to 1. Positive is forward, left and counterclockwise, as
     * the robot sees it, so negate all three gamepad sticks. Full stick is full power.
     *
     * <p>periodic() sets the motors, and they keep going until the next call. The sticks take over
     * from a path at once. To let a path finish first, call this only while {@link #isBusy} is false.
     */
    public void drive(double forward, double left, double turn) {
        drive(new ChassisSpeeds(forward, left, turn), null);
    }

    /**
     * The same, but forward and left are the driver's. driverHeading is the way the driver faces the
     * field, in radians, such as 0 for one alliance and Math.PI for the other. If the localizer has
     * no data this keeps using the last heading.
     */
    public void driveFieldCentric(double forward, double left, double turn, double driverHeading) {
        drive(new ChassisSpeeds(forward, left, turn), driverHeading);
    }

    private void drive(ChassisSpeeds sticks, Double driverHeading) {
        if (status == Status.FOLLOWING) status = Status.STOPPED;
        if (mode != Mode.STICKS) {
            teleOp.release();
            drivetrain.startTeleOp();
        }
        mode = Mode.STICKS;
        teleOp.setSticks(sticks, driverHeading);
    }

    /**
     * While the sticks drive, the robot goes to this field x and stays on it, and the sticks only
     * move it along y. It uses the config's gains and limits, and gets its power before the sticks
     * do. The lock stays until unlockX(). A target that is not a number is ignored.
     */
    public void lockX(double x) {
        if (isFinite(x)) teleOp.x = x;
    }

    /** Like {@link #lockX}, for the field's y. */
    public void lockY(double y) {
        if (isFinite(y)) teleOp.y = y;
    }

    /** Like {@link #lockX}, for the heading. The robot turns the short way around. */
    public void lockHeading(double radians) {
        if (isFinite(radians)) teleOp.heading = radians;
    }

    public void unlockX() {
        teleOp.x = null;
    }

    public void unlockY() {
        teleOp.y = null;
    }

    public void unlockHeading() {
        teleOp.heading = null;
    }

    public void unlockAll() {
        unlockX();
        unlockY();
        unlockHeading();
    }

    public boolean xLocked() {
        return teleOp.x != null;
    }

    public boolean yLocked() {
        return teleOp.y != null;
    }

    public boolean headingLocked() {
        return teleOp.heading != null;
    }

    /**
     * True while every locked axis is within the config's tolerance of its target. The robot may
     * still be moving through it, so check {@link #speed} too if it has to stand still.
     */
    public boolean atLocks() {
        return (teleOp.x == null || Math.abs(teleOp.x - pose.x) < config.positionTolerance)
                && (teleOp.y == null || Math.abs(teleOp.y - pose.y) < config.positionTolerance)
                && (teleOp.heading == null || Math.abs(Heading.turn(pose.heading, teleOp.heading))
                        < Math.toRadians(config.headingToleranceDegrees));
    }

    /** Tells the localizer where the robot is. A pose that is not a number is ignored. */
    public void setPose(Pose2d pose) {
        if (!isFinite(pose)) return;
        localizer.setPose(pose);
        controller.rotate(pose.heading - this.pose.heading);
        teleOp.rotate(pose.heading - this.pose.heading);
        this.pose = pose;
        acceleration = ChassisSpeeds.ZERO;
        velocityIsFresh = false;
    }

    /** Runs at the end of every periodic(), for example to log or draw. A new action replaces the last one. */
    public void onLoop(Consumer<Follower> action) {
        onLoop = Objects.requireNonNull(action, "action");
    }

    /** Call once per loop. A second call within a millisecond does nothing. */
    public void periodic() {
        long now = clock.nanoTime();
        double dt = lastNanos == null ? FIRST_LOOP_S : (now - lastNanos) * 1e-9;
        if (dt < MIN_LOOP_S) return;
        lastNanos = now;
        loopSeconds = dt;

        boolean measured = measure(dt);
        if (mode == Mode.PATH) followPath(now, dt, measured);
        else if (mode == Mode.STICKS) followSticks(Math.min(dt, MAX_CONTROL_STEP_S), measured);
        onLoop.accept(this);
    }

    /** Returns false, and keeps the last good state, when the localizer's reading is not a number. */
    private boolean measure(double dt) {
        localizer.update();
        double volts = drivetrain.batteryVolts();
        batteryVolts = volts >= LOWEST_REAL_VOLTS ? volts : config.nominalVolts;
        Pose2d newPose = localizer.pose();
        ChassisSpeeds newVelocity = localizer.fieldVelocity();
        if (!isFinite(newPose) || !isFinite(newVelocity.vx + newVelocity.vy + newVelocity.omega)) {
            velocityIsFresh = false;
            return false;
        }
        pose = newPose;
        if (velocityIsFresh) {
            ChassisSpeeds raw = newVelocity.minus(velocity).times(1 / dt);
            acceleration = acceleration.plus(raw.minus(acceleration).times(dt / (ACCELERATION_FILTER_S + dt)));
        }
        velocity = newVelocity;
        velocityIsFresh = true;
        return true;
    }

    private static boolean isFinite(Pose2d pose) {
        return isFinite(pose.x + pose.y + pose.heading);
    }

    private static boolean isFinite(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value);
    }

    private void followPath(long now, double dt, boolean measured) {
        // The time before the path was not time to speed up in.
        double step = Math.min(dt, startNanos == null ? FIRST_LOOP_S : MAX_CONTROL_STEP_S);
        if (startNanos == null) startNanos = now;
        boolean ready = measured && config.problem() == null;
        if (ready) controller.update(pose, velocity, step);
        else controller.release();
        if (status == Status.FOLLOWING) {
            elapsedSeconds = (now - startNanos) * 1e-9;
            if (controller.arrived) status = Status.ARRIVED;
            else if (elapsedSeconds > timeoutSeconds) status = Status.TIMED_OUT;
        }
        if (status == Status.TIMED_OUT || (status == Status.ARRIVED && !holdEnd)) {
            stop();
            return;
        }
        if (ready) move(controller.velocity, controller.acceleration, controller.velocity.minus(robotVelocity()));
        else stopMotors();
    }

    private void followSticks(double dt, boolean measured) {
        if (config.problem() != null) {
            teleOp.release();
            stopMotors();
            return;
        }
        if (measured) teleOp.update(pose, velocity, batteryVolts, dt);
        else teleOp.updateWithoutReading(pose, batteryVolts);
        move(teleOp.velocity, teleOp.acceleration, teleOp.correction);
    }

    private void move(ChassisSpeeds velocity, ChassisSpeeds acceleration, ChassisSpeeds velocityError) {
        targetVelocity = velocity;
        targetAcceleration = acceleration;
        double[] volts = feedforward.wheelVolts(velocity, acceleration);
        double[] wheelError = kinematics.toWheels(velocityError);
        for (int i = 0; i < volts.length; i++) {
            volts[i] += config.velocityKp * wheelError[i];
            if (!isFinite(volts[i])) {
                stopMotors();
                return;
            }
        }
        // A motor takes a power from -1 to 1, which is that share of the battery's volts.
        Kinematics.desaturate(volts, batteryVolts);
        for (int i = 0; i < volts.length; i++) volts[i] /= batteryVolts;
        setPowers(volts);
    }

    private void stopMotors() {
        targetVelocity = ChassisSpeeds.ZERO;
        targetAcceleration = ChassisSpeeds.ZERO;
        setPowers(new double[wheelPowers.length]);
    }

    private void setPowers(double[] powers) {
        wheelPowers = powers;
        drivetrain.setPowers(powers);
    }

    public Status status() {
        return status;
    }

    /** True while the robot is on its way along a path. */
    public boolean isBusy() {
        return status == Status.FOLLOWING;
    }

    /**
     * True once there is nothing left to wait for: the robot arrived, ran out of time or was
     * stopped. Check {@link #status} to tell which.
     */
    public boolean isFinished() {
        return status != Status.IDLE && status != Status.FOLLOWING;
    }

    /** True while the robot has arrived and is holding the end pose. */
    public boolean isHolding() {
        return mode == Mode.PATH && status == Status.ARRIVED;
    }

    public Pose2d pose() {
        return pose;
    }

    /** Velocity along the field's axes. */
    public ChassisSpeeds velocity() {
        return velocity;
    }

    /** Velocity as the robot sees it: vx forward, vy left. */
    public ChassisSpeeds robotVelocity() {
        return velocity.fieldToRobot(pose.heading);
    }

    /** How fast the robot moves in any direction. */
    public double speed() {
        return velocity.speed();
    }

    public double angularVelocity() {
        return velocity.omega;
    }

    /**
     * Acceleration along the field's axes. It comes from the change in velocity, smoothed over
     * about 0.1 s, so it lags a little. targetAcceleration() is clean.
     */
    public ChassisSpeeds acceleration() {
        return acceleration;
    }

    public ChassisSpeeds robotAcceleration() {
        return acceleration.fieldToRobot(pose.heading);
    }

    public double angularAcceleration() {
        return acceleration.omega;
    }

    /** The point of the path the robot is at. */
    public Pose2d closestPose() {
        return controller.closest.pose;
    }

    /** The point of the path the robot is driving toward. */
    public Pose2d lookaheadPose() {
        return controller.lookahead;
    }

    /** The robot-frame velocity the follower is asking for. */
    public ChassisSpeeds targetVelocity() {
        return targetVelocity;
    }

    /** The speed the path plans where the robot is. The robot asks for less while it speeds up. */
    public double plannedSpeed() {
        return controller.closest.speed;
    }

    /** The robot-frame acceleration the follower is asking for. */
    public ChassisSpeeds targetAcceleration() {
        return targetAcceleration;
    }

    /** How far the robot is to the left of the path. Negative is to the right. */
    public double crossTrackError() {
        PathPoint closest = controller.closest;
        return new ChassisSpeeds(pose.x - closest.pose.x, pose.y - closest.pose.y, 0)
                .fieldToRobot(closest.direction).vy;
    }

    /** How far the robot still has to turn to the path's heading or a locked one, counterclockwise positive. */
    public double headingError() {
        boolean locked = mode == Mode.STICKS && headingLocked();
        return Heading.turn(pose.heading, locked ? teleOp.heading : controller.targetHeading);
    }

    /** Target minus measured velocity, in the robot frame. */
    public ChassisSpeeds velocityError() {
        return targetVelocity.minus(robotVelocity());
    }

    /** Straight-line distance to the end of the path. */
    public double distanceToEnd() {
        return pose.distanceTo(path.end());
    }

    /** The path being followed, or the last one. */
    public Path path() {
        return path;
    }

    /** Which part of the path the robot is on, counting each call on Path from 0. */
    public int segment() {
        return controller.closest.segment;
    }

    /** 1 / turn radius of the path where the robot is, positive when it bends left. */
    public double curvature() {
        return controller.closest.curvature;
    }

    /** Distance along the path from its start to where the robot is. */
    public double distanceDriven() {
        return controller.closest.distance;
    }

    public double distanceRemaining() {
        return length - distanceDriven();
    }

    /** Share of the path's distance driven, from 0 to 1. Turning in place adds no distance. */
    public double completion() {
        if (status == Status.ARRIVED) return 1;
        return length > 0 ? distanceDriven() / length : 0;
    }

    /** Time since the first periodic() of this path. It stops counting when the path is finished. */
    public double elapsedSeconds() {
        return elapsedSeconds;
    }

    /** The last powers the follower set, in the order of the drivetrain's kinematics. */
    public double[] wheelPowers() {
        return wheelPowers.clone();
    }

    public double batteryVolts() {
        return batteryVolts;
    }

    /** Time between the last two calls to periodic(). */
    public double loopSeconds() {
        return loopSeconds;
    }
}
