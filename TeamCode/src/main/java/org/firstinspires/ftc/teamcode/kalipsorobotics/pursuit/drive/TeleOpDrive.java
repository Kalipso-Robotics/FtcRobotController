package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.math.MathUtil;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Heading;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;

/**
 * Turns the driver's sticks into the velocity to command. A locked axis ignores the sticks and
 * drives itself to its target, with the gains and limits a path uses. When the motors cannot do both,
 * the locked axes come first and the sticks get the power that is left.
 */
final class TeleOpDrive {
    private static final ChassisSpeeds FORWARD = new ChassisSpeeds(1, 0, 0);
    private static final ChassisSpeeds LEFT = new ChassisSpeeds(0, 1, 0);
    private static final ChassisSpeeds TURN = new ChassisSpeeds(0, 0, 1);

    private final FollowerConfig config;
    private final DriveFeedforward feedforward;

    // Where each axis is locked, or null while the sticks have it.
    Double x;
    Double y;
    Double heading;

    private ChassisSpeeds sticks = ChassisSpeeds.ZERO;
    /** Null when the sticks are robot-centric. */
    private Double driverHeading;
    /** The field velocity last asked for on the locked axes, or null to start from the robot's own. */
    private ChassisSpeeds command;

    // Results of the last update, in the robot frame.
    ChassisSpeeds velocity = ChassisSpeeds.ZERO;
    ChassisSpeeds acceleration = ChassisSpeeds.ZERO;
    /** How far the locked axes are off their velocity. The sticks get no correction. */
    ChassisSpeeds correction = ChassisSpeeds.ZERO;

    TeleOpDrive(FollowerConfig config, DriveFeedforward feedforward) {
        this.config = config;
        this.feedforward = feedforward;
    }

    void setSticks(ChassisSpeeds sticks, Double driverHeading) {
        this.sticks = sticks;
        this.driverHeading = driverHeading;
    }

    /** Call this when something else drove, so a lock starts from the robot's own speed. */
    void release() {
        command = null;
    }

    void update(Pose2d pose, ChassisSpeeds fieldVelocity, double volts, double dt) {
        ChassisSpeeds last = command == null ? fieldVelocity : command;
        double accel = config.maxAccel;
        double turnAccel = feedforward.maxAccel(TURN, 0);
        ChassisSpeeds toTargets = new ChassisSpeeds(
                ramp(last.vx, x == null ? 0 : x - pose.x, config.positionKp, config.maxSpeed, accel, dt),
                ramp(last.vy, y == null ? 0 : y - pose.y, config.positionKp, config.maxSpeed, accel, dt),
                ramp(last.omega, heading == null ? 0 : Heading.turn(pose.heading, heading),
                        config.headingKp, feedforward.maxSpeed(TURN), turnAccel, dt));
        command = lockedOr(toTargets, fieldVelocity);
        acceleration = lockedOr(command.minus(last).times(1 / dt), ChassisSpeeds.ZERO).fieldToRobot(pose.heading);
        correction = command.minus(fieldVelocity).fieldToRobot(pose.heading);
        ChassisSpeeds locked = lockedOr(command, ChassisSpeeds.ZERO).fieldToRobot(pose.heading);
        ChassisSpeeds free = lockedOr(ChassisSpeeds.ZERO, fromSticks(pose, volts)).fieldToRobot(pose.heading);
        double share = feedforward.shareLeft(free, locked, acceleration, correction, volts);
        velocity = locked.plus(free.times(share));
    }

    /** Drives the free axes when there is no reading. The locked ones stand still. */
    void updateWithoutReading(Pose2d lastPose, double volts) {
        release();
        velocity = lockedOr(ChassisSpeeds.ZERO, fromSticks(lastPose, volts)).fieldToRobot(lastPose.heading);
        acceleration = ChassisSpeeds.ZERO;
        correction = ChassisSpeeds.ZERO;
    }

    /** The field velocity the sticks ask for, with a full stick at the speed of full power. */
    private ChassisSpeeds fromSticks(Pose2d pose, double volts) {
        ChassisSpeeds robot = driverHeading == null ? sticks : sticks.fieldToRobot(pose.heading - driverHeading);
        return new ChassisSpeeds(
                robot.vx * feedforward.topSpeed(FORWARD, volts),
                robot.vy * feedforward.topSpeed(LEFT, volts),
                robot.omega * feedforward.topSpeed(TURN, volts)).robotToField(pose.heading);
    }

    /** The locked axes of one motion, with the free axes of another. */
    private ChassisSpeeds lockedOr(ChassisSpeeds locked, ChassisSpeeds free) {
        return new ChassisSpeeds(
                x == null ? free.vx : locked.vx,
                y == null ? free.vy : locked.vy,
                heading == null ? free.omega : locked.omega);
    }

    /** The next speed toward a target, within a top speed and an acceleration. */
    private static double ramp(double last, double error, double kP, double maxSpeed, double maxAccel, double dt) {
        double wanted = MathUtil.clamp(DriveFeedforward.approachSpeed(error, kP, maxAccel), -maxSpeed, maxSpeed);
        return MathUtil.clamp(wanted, last - maxAccel * dt, last + maxAccel * dt);
    }
}
