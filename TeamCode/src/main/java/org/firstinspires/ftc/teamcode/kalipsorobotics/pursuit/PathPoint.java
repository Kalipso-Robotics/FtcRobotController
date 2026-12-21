package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

/** One sample of a path leg. */
public final class PathPoint {
    public final Pose2d pose;
    /** Arc length from the start of the leg, in mm. */
    public final double distance;
    /** 1 / turn radius, in 1/mm. */
    public final double curvature;
    /** Heading change per mm travelled, in rad/mm. */
    public final double headingRate;
    /** The fastest the robot may pass this point and still brake for everything after it, in mm/s. */
    public final double speed;

    PathPoint(Pose2d pose, double distance, double curvature, double headingRate, double speed) {
        this.pose = pose;
        this.distance = distance;
        this.curvature = curvature;
        this.headingRate = headingRate;
        this.speed = speed;
    }
}
