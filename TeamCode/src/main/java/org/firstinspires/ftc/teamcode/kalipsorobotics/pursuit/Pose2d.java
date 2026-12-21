package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;

/** Field pose in mm and radians, in the odometry frame. */
public final class Pose2d {
    public final double x;
    public final double y;
    public final double heading;

    public Pose2d(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
    }

    public static Pose2d of(Position position) {
        return new Pose2d(position.getX(), position.getY(), position.getTheta());
    }

    public double distanceTo(Pose2d other) {
        return Math.hypot(other.x - x, other.y - y);
    }

    @Override
    public String toString() {
        return String.format("x=%.1f y=%.1f headingDeg=%.1f", x, y, Math.toDegrees(heading));
    }
}
