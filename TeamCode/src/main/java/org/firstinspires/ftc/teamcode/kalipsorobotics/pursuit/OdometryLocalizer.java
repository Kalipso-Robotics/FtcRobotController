package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

/** Reads the pose and velocity the odometry thread publishes on SharedData. */
public final class OdometryLocalizer implements Localizer {
    private static final double PER_MS_TO_PER_S = 1000;

    @Override
    public Pose2d pose() {
        return Pose2d.of(SharedData.getOdometryWheelIMUPosition());
    }

    @Override
    public ChassisSpeeds fieldVelocity() {
        Velocity v = SharedData.peekOdometryWheelIMUVelocity();
        return new ChassisSpeeds(v.getX(), v.getY(), v.getTheta()).times(PER_MS_TO_PER_S);
    }
}
