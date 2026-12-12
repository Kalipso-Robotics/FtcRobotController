package org.firstinspires.ftc.teamcode.kalipsorobotics.localization;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

/** Re-zero odometry x/y by the Limelight offset (the window-averaged one AprilTagDetectionAction publishes). */
public class ResetOdometryToLimelight extends Action {
    public static final String TAG = "Vision_OdoReset";

    Turret turret;

    public ResetOdometryToLimelight(Turret turret) {
        this.turret = turret;
    }

    @Override
    protected void update() {
        double fixAgeMs = SharedData.getLimelightFixAgeMs();
        if (fixAgeMs > AprilTagConfig.MAX_FIX_AGE_MS) {
            KLog.d(TAG, () -> "event=skip reason=noFreshFix ageMs=" + fixAgeMs);
            isDone = true;
            return;
        }
        // No turret encoder: while the servo is still travelling, the commanded angle is not where the camera points.
        if (turret.isMoving()) {
            KLog.d(TAG, "event=skip reason=turretMoving");
            isDone = true;
            return;
        }
        // The offsets go onto the pose NOW (the fix can be up to MAX_FIX_AGE_MS old, and the robot may have moved since).
        // Heading too when the tags gave one (2+ tags) and AprilTagConfig.REZERO_HEADING is on; it is skipped if it is
        // further than MAX_HEADING_FIX_DEG from the IMU (most likely the turret is not where it was commanded).
        Position odometry = SharedData.getOdometryWheelIMUPosition();
        double[] offset = SharedData.getLimelightOffset();
        double offTheta = SharedData.getLimelightHeadingOffsetRad();
        String headingNote;
        double newTheta = odometry.getTheta();
        if (!AprilTagConfig.REZERO_HEADING) {
            headingNote = "off";
        } else if (Double.isNaN(offTheta)) {
            headingNote = "noTagHeading";
        } else if (Math.abs(Math.toDegrees(offTheta)) > AprilTagConfig.MAX_HEADING_FIX_DEG) {
            headingNote = "tooBig";
        } else {
            headingNote = "applied";
            newTheta = MathFunctions.angleWrapRad(odometry.getTheta() + offTheta);
        }
        Position limelightGlobalPosition = new Position(odometry.getX() + offset[0], odometry.getY() + offset[1], newTheta);
        String why = headingNote;
        KLog.d(TAG, () -> String.format(java.util.Locale.US,
                "event=reset from=%s to=%s offX=%.0f offY=%.0f offDeg=%.1f heading=%s fixAgeMs=%.0f",
                odometry, limelightGlobalPosition, offset[0], offset[1], Math.toDegrees(offTheta), why, fixAgeMs));
        SharedData.setOdometryWheelPosition(limelightGlobalPosition);
        SharedData.setOdometryWheelIMUPosition(limelightGlobalPosition);
        SharedData.noteOdometryJump();
        SharedData.clearLimelightFix(); // the old offset is now applied; the next rezero waits for fresh frames
        isDone = true;
    }
}
