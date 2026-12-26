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

    /** Call this when the pose is set to a new heading, because the command is along the field's axes. */
    void rotate(double angle) {
        if (command != null) command = command.robotToField(angle);
    }

    void update(Pose2d pose, ChassisSpeeds fieldVelocity, double volts, double dt) {
        ChassisSpeeds last = lockedOr(command == null ? fieldVelocity : command, ChassisSpeeds.ZERO);
        ChassisSpeeds change = toTargets(pose).minus(last);
        double mostTurn = feedforward.maxAccel(TURN, 0) * dt;
        change = withinGrip(change, last, config.maxAccel * dt)
                .plus(new ChassisSpeeds(0, 0, MathUtil.clamp(change.omega, -mostTurn, mostTurn)));
        command = lockedOr(last.plus(change), fieldVelocity);
        acceleration = change.times(1 / dt).fieldToRobot(pose.heading);
        correction = command.minus(fieldVelocity).fieldToRobot(pose.heading);
        ChassisSpeeds locked = lockedOr(command, ChassisSpeeds.ZERO).fieldToRobot(pose.heading);
        ChassisSpeeds free = lockedOr(ChassisSpeeds.ZERO, fromSticks(pose, volts)).fieldToRobot(pose.heading);
        velocity = locked.plus(free.times(feedforward.shareLeft(free, locked, acceleration, correction, volts)));
    }

    /** Braking comes first, or a lock added while another one brakes would make that one overshoot. */
    private static ChassisSpeeds withinGrip(ChassisSpeeds change, ChassisSpeeds last, double most) {
        double speed = Math.max(last.speed(), 1e-6);
        double along = (change.vx * last.vx + change.vy * last.vy) / speed;
        double braking = MathUtil.clamp(along, -most, 0);
        ChassisSpeeds brake = new ChassisSpeeds(last.vx, last.vy, 0).times(braking / speed);
        ChassisSpeeds rest = new ChassisSpeeds(change.vx - brake.vx, change.vy - brake.vy, 0);
        double left = Math.sqrt(most * most - braking * braking);
        return brake.plus(rest.times(Math.min(1, left / Math.max(rest.speed(), 1e-6))));
    }

    /** The velocity that brings the locked axes to their targets. With x and y both locked it is a straight line. */
    private ChassisSpeeds toTargets(Pose2d pose) {
        ChassisSpeeds error = new ChassisSpeeds(x == null ? 0 : x - pose.x, y == null ? 0 : y - pose.y, 0);
        double distance = error.speed();
        double speed = Math.min(config.maxSpeed,
                DriveFeedforward.approachSpeed(distance, config.positionKp, config.maxAccel));
        double turn = heading == null ? 0 : Heading.turn(pose.heading, heading);
        double maxTurn = feedforward.maxSpeed(TURN);
        double omega = DriveFeedforward.approachSpeed(turn, config.headingKp, feedforward.maxAccel(TURN, 0));
        return error.times(speed / Math.max(distance, 1e-6))
                .plus(new ChassisSpeeds(0, 0, MathUtil.clamp(omega, -maxTurn, maxTurn)));
    }

    void updateWithoutReading(Pose2d lastPose, double volts) {
        release();
        velocity = lockedOr(ChassisSpeeds.ZERO, fromSticks(lastPose, volts)).fieldToRobot(lastPose.heading);
        acceleration = ChassisSpeeds.ZERO;
        correction = ChassisSpeeds.ZERO;
    }

    private ChassisSpeeds fromSticks(Pose2d pose, double volts) {
        ChassisSpeeds robot = driverHeading == null ? sticks : sticks.fieldToRobot(pose.heading - driverHeading);
        return new ChassisSpeeds(
                robot.vx * feedforward.topSpeed(FORWARD, volts),
                robot.vy * feedforward.topSpeed(LEFT, volts),
                robot.omega * feedforward.topSpeed(TURN, volts)).robotToField(pose.heading);
    }

    private ChassisSpeeds lockedOr(ChassisSpeeds locked, ChassisSpeeds free) {
        return new ChassisSpeeds(
                x == null ? free.vx : locked.vx,
                y == null ? free.vy : locked.vy,
                heading == null ? free.omega : locked.omega);
    }
}
