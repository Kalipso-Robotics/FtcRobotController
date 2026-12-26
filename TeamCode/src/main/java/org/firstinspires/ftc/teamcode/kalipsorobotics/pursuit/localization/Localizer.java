package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;

/**
 * Says where the robot is and how fast it moves. {@link Pose2d} describes the coordinates. Return NaN
 * in the pose or the velocity while there is no data. On a path the follower then stops the motors.
 * With the sticks it stops only the locked axes.
 */
public interface Localizer {
    /** Reads the sensors. The follower calls this once per loop, before the getters. */
    void update();

    /** Never null, also before the first update(). */
    Pose2d pose();

    /** Velocity along the field's axes, not the robot's. */
    ChassisSpeeds fieldVelocity();

    /** Says where the robot is now, for example at the start of a match. */
    void setPose(Pose2d pose);
}
