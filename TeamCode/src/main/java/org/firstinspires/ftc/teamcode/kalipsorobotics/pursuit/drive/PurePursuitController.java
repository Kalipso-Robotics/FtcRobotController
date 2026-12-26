package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.math.MathUtil;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Heading;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;

import java.util.List;

/**
 * Turns a pose into the velocity and acceleration to command, one leg of the path at a time. The
 * robot drives toward a point one lookahead further along the leg at the planned speed, and its
 * heading is controlled separately. Within one lookahead of the end of a leg it drives at the end
 * pose with a speed set by the distance left, which is also how it holds a pose.
 */
final class PurePursuitController {
    private static final ChassisSpeeds PURE_TURN = new ChassisSpeeds(0, 0, 1);
    /** Times maxAccel, because a path may brake and corner at maxAccel at the same time. */
    private static final double MAX_CHANGE = Math.sqrt(2);

    private final List<List<PathPoint>> legs;
    private final FollowerConfig config;
    private final DriveFeedforward feedforward;
    private int leg;
    private int index;
    /** The field velocity last asked for, or null to start from the robot's own. */
    private ChassisSpeeds command;

    // Results of the last update. The velocities are in the robot frame.
    PathPoint closest;
    Pose2d lookahead;
    double targetHeading;
    ChassisSpeeds velocity = ChassisSpeeds.ZERO;
    ChassisSpeeds acceleration = ChassisSpeeds.ZERO;
    /** True while the robot is at the end of the path, within tolerance and nearly at rest. */
    boolean arrived;

    PurePursuitController(List<List<PathPoint>> legs, FollowerConfig config, DriveFeedforward feedforward) {
        this.legs = legs;
        this.config = config;
        this.feedforward = feedforward;
        closest = legs.get(0).get(0);
        lookahead = closest.pose;
        targetHeading = closest.pose.heading;
    }

    /** Call this when the motors were off, so the next update starts from the robot's own speed. */
    void release() {
        command = null;
    }

    /** Call this when the pose is set to a new heading, because the command is along the field's axes. */
    void rotate(double angle) {
        if (command != null) command = command.robotToField(angle);
    }

    void update(Pose2d pose, ChassisSpeeds fieldVelocity, double dt) {
        List<PathPoint> points = legs.get(leg);
        while (index + 1 < points.size()
                && pose.distanceTo(points.get(index + 1).pose) <= pose.distanceTo(points.get(index).pose)) {
            index++;
        }
        // Where the path turns back sharply, the next points are farther away before they are closer.
        double window = points.get(index).distance + config.lookahead;
        for (int i = index + 1; i < points.size() && points.get(i).distance <= window; i++) {
            if (pose.distanceTo(points.get(i).pose) <= pose.distanceTo(points.get(index).pose)) index = i;
        }
        closest = points.get(index);
        PathPoint end = points.get(points.size() - 1);
        boolean ending = end.distance - closest.distance <= config.lookahead;
        int ahead = ending ? points.size() - 1 : index;
        while (ahead < points.size() - 1 && points.get(ahead).distance < closest.distance + config.lookahead
                && closest.pose.distanceTo(points.get(ahead + 1).pose) >= closest.pose.distanceTo(points.get(ahead).pose)) {
            ahead++;
        }
        lookahead = points.get(ahead).pose;

        double toTarget = pose.distanceTo(lookahead);
        ChassisSpeeds direction = toTarget < 1e-6 ? ChassisSpeeds.ZERO : new ChassisSpeeds(
                (lookahead.x - pose.x) / toTarget, (lookahead.y - pose.y) / toTarget,
                ending ? 0 : closest.headingRate).fieldToRobot(pose.heading);

        double limit = ending
                ? Math.min(config.maxSpeed, DriveFeedforward.approachSpeed(toTarget, config.positionKp, config.maxAccel))
                : closest.speed;
        ChassisSpeeds last = (command == null ? fieldVelocity : command).fieldToRobot(pose.heading);
        double lastSpeed = Math.max(0, last.vx * direction.vx + last.vy * direction.vy);
        double speed = Math.min(limit, lastSpeed + feedforward.maxAccel(direction, lastSpeed) * dt);
        double accel = MathUtil.clamp((speed - lastSpeed) / dt, -config.maxAccel, config.maxAccel);

        ChassisSpeeds change = new ChassisSpeeds(direction.vx * speed - last.vx, direction.vy * speed - last.vy, 0);
        double most = MAX_CHANGE * config.maxAccel * dt;
        if (change.speed() > most) change = change.times(most / change.speed());

        targetHeading = (ending ? end : closest).pose.heading;
        double headingError = Heading.turn(pose.heading, targetHeading);
        double maxTurn = feedforward.maxSpeed(PURE_TURN);
        double omega = speed * direction.omega + DriveFeedforward.approachSpeed(
                headingError, config.headingKp, feedforward.maxAccel(PURE_TURN, 0));
        velocity = new ChassisSpeeds(last.vx + change.vx, last.vy + change.vy, MathUtil.clamp(omega, -maxTurn, maxTurn));
        command = velocity.robotToField(pose.heading);
        acceleration = new ChassisSpeeds(direction.vx * accel, direction.vy * accel, 0);

        double headingTolerance = Math.toRadians(config.headingToleranceDegrees);
        boolean legDone = ending
                && toTarget < config.positionTolerance
                && Math.abs(headingError) < headingTolerance
                && fieldVelocity.speed() < config.positionKp * config.positionTolerance
                && Math.abs(fieldVelocity.omega) < config.headingKp * headingTolerance;
        boolean lastLeg = leg == legs.size() - 1;
        arrived = legDone && lastLeg;
        if (arrived) {
            index = points.size() - 1;
            closest = end;
        } else if (legDone) {
            leg++;
            index = 0;
        }
    }
}
