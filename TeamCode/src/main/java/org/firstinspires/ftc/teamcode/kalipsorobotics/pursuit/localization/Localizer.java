package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;

/** Says where the robot is and how fast it moves. {@link Pose2d} describes the coordinates. */
public interface Localizer {
    /** Reads the sensors. The follower calls this once per loop, before the getters. */
    void update();

    Pose2d pose();

    /** Velocity along the field's axes, not the robot's. */
    ChassisSpeeds fieldVelocity();

    /** Says where the robot is now, for example at the start of a match. */
    void setPose(Pose2d pose);
}
