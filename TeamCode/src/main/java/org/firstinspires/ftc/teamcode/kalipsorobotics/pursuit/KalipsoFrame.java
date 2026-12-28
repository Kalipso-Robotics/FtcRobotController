package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;

/**
 * Converts between Kalipso's field frame (mm, clockwise headings, one frame per alliance) and the
 * path follower's (Pedro Pathing's: inches, counterclockwise). The two are mirror images of each
 * other. Both field centers line up, so the size each frame gives the field does not matter.
 */
public final class KalipsoFrame {
    public static final double MM_PER_INCH = 25.4;
    private static final double KALIPSO_CENTER_MM = FieldConfig.FIELD_MM / 2;
    private static final double PEDRO_CENTER = 72;

    private KalipsoFrame() {}

    public static Pose2d toPedro(Position p) {
        return toPedro(p.getX(), p.getY(), p.getTheta());
    }

    public static Pose2d toPedro(double xMm, double yMm, double theta) {
        return new Pose2d(PEDRO_CENTER + (xMm - KALIPSO_CENTER_MM) / MM_PER_INCH,
                PEDRO_CENTER - (yMm - KALIPSO_CENTER_MM) / MM_PER_INCH, -theta);
    }

    public static Position toKalipso(Pose2d pose) {
        return new Position(KALIPSO_CENTER_MM + (pose.x - PEDRO_CENTER) * MM_PER_INCH,
                KALIPSO_CENTER_MM - (pose.y - PEDRO_CENTER) * MM_PER_INCH, -pose.heading);
    }

    /** A velocity in mm/s and rad/s, along the field's axes or the robot's. */
    public static ChassisSpeeds velocityToPedro(double vx, double vy, double omega) {
        return new ChassisSpeeds(vx / MM_PER_INCH, -vy / MM_PER_INCH, -omega);
    }

    /** The same velocity in mm/s, with Kalipso's signs: y to the robot's right, omega clockwise. */
    public static ChassisSpeeds velocityToKalipso(ChassisSpeeds v) {
        return new ChassisSpeeds(v.vx * MM_PER_INCH, -v.vy * MM_PER_INCH, -v.omega);
    }
}
