package org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;

/** What the VisionWindow says right now. pose / poseP are null when there are no samples. */
public final class VisionPose {
    /** theta = median heading; x, y = medians of (tag on the field - tag in the robot turned by that heading). */
    public final Position pose;
    /** Single-pass, p-based medians: logged to compare with pose. */
    public final Position poseP;
    /**
     * x, y worked out with ODOMETRY's heading (theta = odometry's). Written whenever the vision heading is not applied,
     * so a wrong vision heading never leaks into x/y. null when there are no samples or no odometry heading was given.
     */
    public final Position poseOdoHeading;
    public final int samples;
    public final double spreadMm;  // farthest sample from the median pose
    public final double spreadDeg; // farthest sample heading from the median heading

    public VisionPose(Position pose, Position poseP, int samples, double spreadMm, double spreadDeg) {
        this(pose, poseP, null, samples, spreadMm, spreadDeg);
    }

    public VisionPose(Position pose, Position poseP, Position poseOdoHeading, int samples, double spreadMm, double spreadDeg) {
        this.pose = pose;
        this.poseP = poseP;
        this.poseOdoHeading = poseOdoHeading;
        this.samples = samples;
        this.spreadMm = spreadMm;
        this.spreadDeg = spreadDeg;
    }
}
