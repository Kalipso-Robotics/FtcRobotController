package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;

/** One sample of a path, with the speed planned for it. */
final class PathPoint {
    final Pose2d pose;
    /** Which part of the path this is on, as in Path.Segment.index. */
    final int segment;
    /** Distance driven since the start of the path. */
    final double distance;
    /** Direction of travel, in radians. */
    final double direction;
    /** 1 / turn radius, positive when the path bends left. */
    final double curvature;
    /** Heading change per inch driven, in radians. */
    final double headingRate;
    /** The fastest the robot may pass this point and still brake for everything after it. */
    final double speed;

    PathPoint(Pose2d pose, int segment, double distance, double direction, double curvature,
              double headingRate, double speed) {
        this.pose = pose;
        this.segment = segment;
        this.distance = distance;
        this.direction = direction;
        this.curvature = curvature;
        this.headingRate = headingRate;
        this.speed = speed;
    }
}
