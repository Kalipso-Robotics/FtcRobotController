package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;

import java.util.List;

/**
 * Turns a pose into the robot-frame velocity and acceleration to command, one path leg at a time.
 * The robot drives toward a point one lookahead further along the leg, at the path's speed limit,
 * and its heading is controlled separately. Near the end of a leg it drives at the end point with
 * a speed set by the distance left, which is also how it holds a pose.
 */
public final class PurePursuitController {
    public static final class Reference {
        public final ChassisSpeeds velocity;
        public final ChassisSpeeds accel;

        Reference(ChassisSpeeds velocity, ChassisSpeeds accel) {
            this.velocity = velocity;
            this.accel = accel;
        }
    }

    private static final ChassisSpeeds PURE_TURN = new ChassisSpeeds(0, 0, 1);

    private final Path path;
    private final DriveFeedforward feedforward;
    private final Kinematics kinematics;
    private int leg;
    private int index;
    private double speed;
    private boolean atGoal;

    public PurePursuitController(Path path, DriveFeedforward feedforward, Kinematics kinematics) {
        this.path = path;
        this.feedforward = feedforward;
        this.kinematics = kinematics;
    }

    /** True while the robot is at the end of the last leg, within tolerance and nearly at rest. */
    public boolean atGoal() {
        return atGoal;
    }

    public Reference calculate(Pose2d pose, ChassisSpeeds fieldVelocity, double dtSeconds) {
        List<PathPoint> points = path.legs().get(leg);
        while (index + 1 < points.size()
                && pose.distanceTo(points.get(index + 1).pose) <= pose.distanceTo(points.get(index).pose)) {
            index++;
        }
        PathPoint closest = points.get(index);
        PathPoint end = points.get(points.size() - 1);
        boolean ending = end.distance - closest.distance <= DriveConstants.LOOKAHEAD_MM;

        PathPoint target = end;
        for (int i = index; !ending && i < points.size(); i++) {
            if (points.get(i).distance >= closest.distance + DriveConstants.LOOKAHEAD_MM) {
                target = points.get(i);
                break;
            }
        }
        double toTarget = pose.distanceTo(target.pose);
        ChassisSpeeds direction = toTarget < 1e-6 ? ChassisSpeeds.ZERO : new ChassisSpeeds(
                (target.pose.x - pose.x) / toTarget, (target.pose.y - pose.y) / toTarget,
                ending ? 0 : closest.headingRate).fieldToRobot(pose.heading);

        double limit = ending
                ? DriveConstants.approachSpeed(toTarget, DriveConstants.POSITION_KP, DriveConstants.MAX_ACCEL_MM_S2)
                : closest.speed;
        double next = Math.min(limit, speed + feedforward.maxAccel(kinematics, direction, speed) * dtSeconds);
        double accel = clamp((next - speed) / dtSeconds, DriveConstants.MAX_ACCEL_MM_S2);
        speed = next;

        double headingError = MathFunctions.angleWrapRad((ending ? end : closest).pose.heading - pose.heading);
        double omega = clamp(speed * direction.omega + DriveConstants.approachSpeed(
                        headingError, DriveConstants.HEADING_KP, feedforward.maxAccel(kinematics, PURE_TURN, 0)),
                feedforward.maxSpeed(kinematics, PURE_TURN));

        boolean arrived = ending
                && toTarget < DriveConstants.POSITION_TOLERANCE_MM
                && Math.abs(headingError) < Math.toRadians(DriveConstants.HEADING_TOLERANCE_DEG)
                && fieldVelocity.speed() < DriveConstants.POSITION_KP * DriveConstants.POSITION_TOLERANCE_MM
                && Math.abs(fieldVelocity.omega) < DriveConstants.HEADING_KP * Math.toRadians(DriveConstants.HEADING_TOLERANCE_DEG);
        boolean lastLeg = leg == path.legs().size() - 1;
        atGoal = arrived && lastLeg;
        if (arrived && !lastLeg) {
            leg++;
            index = 0;
        }

        return new Reference(
                new ChassisSpeeds(direction.vx * speed, direction.vy * speed, omega),
                new ChassisSpeeds(direction.vx * accel, direction.vy * accel, 0));
    }

    private static double clamp(double value, double limit) {
        return Math.max(-limit, Math.min(limit, value));
    }
}
