package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.VisionPose;

/** The one rezero decision, pure so the laptop tests it: should odometry be overwritten with the vision pose, and how much of it? */
public final class RezeroDecision {
    private RezeroDecision() {}

    /** The first gate that failed, in this order; OK = every gate passed. */
    public enum Reason { OK, NO_FIELD_MAP, ROBOT_MOVING, TURRET_MOVING, FEW_SAMPLES, TAGS_DISAGREE }

    /** Why heading was or was not written. null when nothing was applied. */
    public enum Heading { APPLIED, TOO_BIG, OFF_AFTER_SHOT }

    public static final class RezeroResult {
        public final boolean applied;
        public final Reason reason;
        public final Heading heading;
        public final Position from;   // odometry before
        public final Position to;     // the pose to write (null when skipped)
        public int rewrites;          // 0 or 1: set by the action's race recheck

        RezeroResult(boolean applied, Reason reason, Heading heading, Position from, Position to) {
            this.applied = applied;
            this.reason = reason;
            this.heading = heading;
            this.from = from;
            this.to = to;
        }
    }

    /**
     * @param vision        the window's pose; null = the field maps did not load
     * @param speedMmPerS   robot speed
     * @param turnDegPerS   robot turn rate
     * @param allowHeading  false = write x/y only (ShootAllAction, until the robot run passes)
     */
    /**
     * The vision pose only if it was published within the last REZERO_WINDOW_MS; older means frames stopped arriving
     * (Limelight unplugged or stalled), so it is treated as no samples. null (no field map) stays null.
     */
    public static VisionPose freshOrEmpty(VisionPose vision, double ageMs) {
        if (vision != null && ageMs <= AprilTagConfig.REZERO_WINDOW_MS) return vision;
        return new VisionPose(null, null, 0, 0, 0); // stale, or nothing published yet: no samples
    }

    /**
     * What decide() gets: null ONLY when the field maps failed to load (-> NO_FIELD_MAP). Maps fine but no frame yet, or
     * a stale pose -> an empty pose (-> FEW_SAMPLES), so the log says what really happened.
     */
    public static VisionPose rezeroInput(boolean fieldMapLoaded, VisionPose vision, double ageMs) {
        return fieldMapLoaded ? freshOrEmpty(vision, ageMs) : null;
    }

    /**
     * After writing `to`, is the pose now closer to the old one (`from`) than to `to`? Then the odometry thread's
     * read-modify-write overwrote our write. The robot is parked, so the comparison is clean. Checked separately for
     * x/y and for heading.
     */
    public static boolean needsRewrite(Position now, Position from, Position to) {
        double toMm = Math.hypot(now.getX() - to.getX(), now.getY() - to.getY());
        double fromMm = Math.hypot(now.getX() - from.getX(), now.getY() - from.getY());
        double toRad = Math.abs(MathFunctions.angleWrapRad(now.getTheta() - to.getTheta()));
        double fromRad = Math.abs(MathFunctions.angleWrapRad(now.getTheta() - from.getTheta()));
        return toMm > fromMm || toRad > fromRad;
    }

    public static RezeroResult decide(VisionPose vision, Position odometry, double speedMmPerS, double turnDegPerS,
                                      boolean turretMoving, boolean allowHeading) {
        if (vision == null) return skip(Reason.NO_FIELD_MAP, odometry);
        if (speedMmPerS > AprilTagConfig.REZERO_MAX_SPEED_MM_S || Math.abs(turnDegPerS) > AprilTagConfig.REZERO_MAX_TURN_DEG_S) {
            return skip(Reason.ROBOT_MOVING, odometry);
        }
        if (turretMoving) return skip(Reason.TURRET_MOVING, odometry);
        if (vision.samples < AprilTagConfig.REZERO_MIN_SAMPLES || vision.pose == null || vision.poseOdoHeading == null) {
            return skip(Reason.FEW_SAMPLES, odometry);
        }
        if (vision.spreadMm > AprilTagConfig.REZERO_MAX_SPREAD_MM || vision.spreadDeg > AprilTagConfig.REZERO_MAX_SPREAD_DEG) {
            return skip(Reason.TAGS_DISAGREE, odometry);
        }

        // Heading only when allowed and close to the IMU's (a big gap is most likely a turret that is not where it was
        // commanded). x/y follows the heading choice: with the vision heading when it is applied, else the x/y worked out
        // with odometry's heading, so a rejected or not-yet-trusted vision heading never leaks into x/y.
        Heading heading;
        double theta = odometry.getTheta();
        double gapDeg = Math.toDegrees(MathFunctions.angleWrapRad(vision.pose.getTheta() - odometry.getTheta()));
        if (!allowHeading) {
            heading = Heading.OFF_AFTER_SHOT;
        } else if (Math.abs(gapDeg) > AprilTagConfig.MAX_HEADING_FIX_DEG) {
            heading = Heading.TOO_BIG;
        } else {
            heading = Heading.APPLIED;
            theta = vision.pose.getTheta();
        }
        Position xy = heading == Heading.APPLIED ? vision.pose : vision.poseOdoHeading;
        return new RezeroResult(true, Reason.OK, heading, odometry, new Position(xy.getX(), xy.getY(), theta));
    }

    private static RezeroResult skip(Reason why, Position odometry) {
        return new RezeroResult(false, why, null, odometry, null);
    }
}
