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

    private final List<List<PathPoint>> legs;
    private final FollowerConfig config;
    private final DriveFeedforward feedforward;
    private int leg;
    private int index;
    private double speed;

    // Results of the last update. The velocities are in the robot frame.
    PathPoint closest;
    Pose2d lookahead;
    double headingError;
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
    }

    void update(Pose2d pose, ChassisSpeeds fieldVelocity, double dt) {
        List<PathPoint> points = legs.get(leg);
        while (index + 1 < points.size()
                && pose.distanceTo(points.get(index + 1).pose) <= pose.distanceTo(points.get(index).pose)) {
            index++;
        }
        closest = points.get(index);
        PathPoint end = points.get(points.size() - 1);
        boolean ending = end.distance - closest.distance <= config.lookahead;
        int ahead = ending ? points.size() - 1 : index;
        while (points.get(ahead).distance < closest.distance + config.lookahead && ahead < points.size() - 1) ahead++;
        lookahead = points.get(ahead).pose;

        double toTarget = pose.distanceTo(lookahead);
        ChassisSpeeds direction = toTarget < 1e-6 ? ChassisSpeeds.ZERO : new ChassisSpeeds(
                (lookahead.x - pose.x) / toTarget, (lookahead.y - pose.y) / toTarget,
                ending ? 0 : closest.headingRate).fieldToRobot(pose.heading);

        double limit = ending
                ? DriveFeedforward.approachSpeed(toTarget, config.positionKp, config.maxAccel)
                : closest.speed;
        double next = Math.min(limit, speed + feedforward.maxAccel(direction, speed) * dt);
        double accel = MathUtil.clamp((next - speed) / dt, -config.maxAccel, config.maxAccel);
        speed = next;

        headingError = Heading.turn(pose.heading, (ending ? end : closest).pose.heading);
        double maxTurn = feedforward.maxSpeed(PURE_TURN);
        double omega = speed * direction.omega + DriveFeedforward.approachSpeed(
                headingError, config.headingKp, feedforward.maxAccel(PURE_TURN, 0));
        velocity = new ChassisSpeeds(direction.vx * speed, direction.vy * speed, MathUtil.clamp(omega, -maxTurn, maxTurn));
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
