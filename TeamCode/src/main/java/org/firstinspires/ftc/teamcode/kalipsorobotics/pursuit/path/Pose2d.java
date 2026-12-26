package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path;

/**
 * Where the robot is on the field, in Pedro Pathing's coordinates: inches from the field's
 * bottom-left corner, x to the right and y up. The heading is in radians, 0 facing +x and
 * counterclockwise positive.
 */
public final class Pose2d {
    public final double x;
    public final double y;
    public final double heading;

    public Pose2d(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
    }

    public static Pose2d degrees(double x, double y, double headingDegrees) {
        return new Pose2d(x, y, Math.toRadians(headingDegrees));
    }

    public Vector2d position() {
        return new Vector2d(x, y);
    }

    public double distanceTo(Pose2d other) {
        return Math.hypot(other.x - x, other.y - y);
    }

    @Override
    public String toString() {
        return String.format("(%.2f, %.2f, %.1f deg)", x, y, Math.toDegrees(heading));
    }
}
