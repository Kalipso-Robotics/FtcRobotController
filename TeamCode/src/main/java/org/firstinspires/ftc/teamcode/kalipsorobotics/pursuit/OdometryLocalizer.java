package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization.Localizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

/** Reads the pose and velocity the odometry thread publishes on SharedData. */
public final class OdometryLocalizer implements Localizer {
    private static final double PER_MS_TO_PER_S = 1000;

    /** The odometry thread already keeps SharedData up to date. */
    @Override
    public void update() {}

    @Override
    public Pose2d pose() {
        return KalipsoFrame.toPedro(SharedData.getOdometryWheelIMUPosition());
    }

    @Override
    public ChassisSpeeds fieldVelocity() {
        Velocity v = SharedData.peekOdometryWheelIMUVelocity();
        return KalipsoFrame.velocityToPedro(
                v.getX() * PER_MS_TO_PER_S, v.getY() * PER_MS_TO_PER_S, v.getTheta() * PER_MS_TO_PER_S);
    }

    @Override
    public void setPose(Pose2d pose) {
        throw new UnsupportedOperationException("The odometry thread owns the pose. Run a ResetOdometryToPos action instead.");
    }
}
