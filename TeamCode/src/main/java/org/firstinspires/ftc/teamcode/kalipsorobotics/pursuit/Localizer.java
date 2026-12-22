package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

/** Where the robot is and how fast it is moving, both in the field frame. */
public interface Localizer {
    Pose2d pose();

    ChassisSpeeds fieldVelocity();
}
