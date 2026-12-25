package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization.Localizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.time.Clock;

import java.util.List;
import java.util.function.Consumer;

/**
 * Drives the robot along a {@link Path}. Call {@link #follow} once, then {@link #periodic} every
 * loop until {@link #isFinished}.
 *
 * <p>periodic() reads the sensors and stores everything the getters return, so all getters describe
 * the same moment and cost nothing to call. With no path to follow it still updates the robot's
 * motion but leaves the motors alone, so TeleOp can drive.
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
        /** stop() was called before arriving. */
        STOPPED
    }

    private static final double FIRST_LOOP_S = 0.02;
    private static final double MIN_LOOP_S = 0.001;
    private static final double MAX_CONTROL_STEP_S = 0.1;
    private static final double ACCELERATION_FILTER_S = 0.1;

    private final Localizer localizer;
    private final Drivetrain drivetrain;
    private final FollowerConfig config;
    private final Clock clock;
    private final Kinematics kinematics;
    private final DriveFeedforward feedforward;
    private Consumer<Follower> onLoop = follower -> {};

    private Status status = Status.IDLE;
    private Path path;
    private PurePursuitController controller;
    private boolean driving;
    private boolean holdEnd;
    private double timeoutSeconds;
    private double length;
    private long startNanos;
    private Long lastNanos;

    private Pose2d pose;
    private ChassisSpeeds velocity = ChassisSpeeds.ZERO;
    private ChassisSpeeds acceleration = ChassisSpeeds.ZERO;
    private boolean velocityIsFresh;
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
        pose = localizer.pose();
        follow(Path.from(pose), false);
        status = Status.IDLE;
        driving = false;
    }

    /** Follows a path, then stops the motors. */
    public void follow(Path path) {
        follow(path, false);
    }

    /** With holdEnd the robot keeps correcting at the end pose after it arrives, until stop(). */
    public void follow(Path path, boolean holdEnd) {
        follow(path, holdEnd, config.timeoutSeconds);
    }

    public void follow(Path path, boolean holdEnd, double timeoutSeconds) {
        this.path = path;
        this.holdEnd = holdEnd;
        this.timeoutSeconds = timeoutSeconds;
        List<List<PathPoint>> legs = Profile.legs(path, config, feedforward);
        length = Profile.endOf(legs);
        controller = new PurePursuitController(legs, config, feedforward);
        startNanos = clock.nanoTime();
        elapsedSeconds = 0;
        status = Status.FOLLOWING;
        driving = true;
    }

    /** Drives to a pose in a straight line and stays there until stop(), however long it takes. */
    public void hold(Pose2d pose) {
        follow(Path.from(pose), true, Double.POSITIVE_INFINITY);
    }

    /** Stops the motors and drops the path. */
    public void stop() {
        if (status == Status.FOLLOWING) status = Status.STOPPED;
        driving = false;
        setPowers(new double[wheelPowers.length]);
    }

    /** Tells the localizer where the robot is. */
    public void setPose(Pose2d pose) {
        localizer.setPose(pose);
        this.pose = pose;
        acceleration = ChassisSpeeds.ZERO;
        velocityIsFresh = false;
    }

    /** Runs at the end of every periodic(), for example to log or draw the follower's state. */
    public void onLoop(Consumer<Follower> action) {
        onLoop = action;
    }

    /** Call once per loop. A second call within a millisecond does nothing. */
    public void periodic() {
        long now = clock.nanoTime();
        double dt = lastNanos == null ? FIRST_LOOP_S : (now - lastNanos) * 1e-9;
        if (dt < MIN_LOOP_S) return;
        lastNanos = now;
        loopSeconds = dt;

        boolean measured = measure(dt);
        // The time before follow() was not time to speed up in.
        double maxStep = elapsedSeconds == 0 ? FIRST_LOOP_S : MAX_CONTROL_STEP_S;
        if (driving) drive(now, Math.min(dt, maxStep), measured);
        onLoop.accept(this);
    }

    /** Returns false, and keeps the last good state, when the localizer's reading is not a number. */
    private boolean measure(double dt) {
        localizer.update();
        batteryVolts = drivetrain.batteryVolts();
        Pose2d newPose = localizer.pose();
        ChassisSpeeds newVelocity = localizer.fieldVelocity();
        double sum = newPose.x + newPose.y + newPose.heading + newVelocity.vx + newVelocity.vy + newVelocity.omega;
        if (Double.isNaN(sum) || Double.isInfinite(sum)) {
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

    private void drive(long now, double dt, boolean measured) {
        controller.update(pose, velocity, dt);
        if (status == Status.FOLLOWING) {
            elapsedSeconds = (now - startNanos) * 1e-9;
            if (controller.arrived) status = Status.ARRIVED;
            else if (elapsedSeconds > timeoutSeconds) status = Status.TIMED_OUT;
        }
        if (status == Status.TIMED_OUT || (status == Status.ARRIVED && !holdEnd)) {
            stop();
            return;
        }
        if (!measured) {
            setPowers(new double[wheelPowers.length]);
            return;
        }

        double[] volts = feedforward.wheelVolts(controller.velocity, controller.acceleration);
        double[] wheelError = kinematics.toWheels(velocityError());
        for (int i = 0; i < volts.length; i++) volts[i] += config.velocityKp * wheelError[i];
        // A motor takes a power from -1 to 1, which is that share of the battery's volts.
        Kinematics.desaturate(volts, batteryVolts);
        for (int i = 0; i < volts.length; i++) volts[i] /= batteryVolts;
        setPowers(volts);
    }

    private void setPowers(double[] powers) {
        wheelPowers = powers;
        drivetrain.setPowers(powers);
    }

    // Status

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
        return driving && status == Status.ARRIVED;
    }

    // Motion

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

    // Target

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
        return driving ? controller.velocity : ChassisSpeeds.ZERO;
    }

    /** The speed the path plans where the robot is. The robot asks for less while it speeds up. */
    public double plannedSpeed() {
        return controller.closest.speed;
    }

    /** The robot-frame acceleration the follower is asking for. */
    public ChassisSpeeds targetAcceleration() {
        return driving ? controller.acceleration : ChassisSpeeds.ZERO;
    }

    // Error

    /** How far the robot is to the left of the path. Negative is to the right. */
    public double crossTrackError() {
        PathPoint closest = controller.closest;
        return new ChassisSpeeds(pose.x - closest.pose.x, pose.y - closest.pose.y, 0)
                .fieldToRobot(closest.direction).vy;
    }

    /** How far the robot still has to turn, counterclockwise positive. */
    public double headingError() {
        return controller.headingError;
    }

    /** Target minus measured velocity, in the robot frame. */
    public ChassisSpeeds velocityError() {
        return targetVelocity().minus(robotVelocity());
    }

    /** Straight-line distance to the end of the path. */
    public double distanceToEnd() {
        return pose.distanceTo(path.end());
    }

    // Progress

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

    /** Time since follow(). It stops counting when the path is finished. */
    public double elapsedSeconds() {
        return elapsedSeconds;
    }

    // Hardware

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
