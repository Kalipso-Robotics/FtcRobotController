package org.firstinspires.ftc.teamcode.kalipsorobotics.localization;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OdometryConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import java.util.Locale;

/**
 * Where the robot will be OdometryConfig.PREDICTION_MS after an odometry sample, if it keeps its velocity:
 * pose + velocity * time, for x, y and heading. The odometry thread calls it and publishes the result with the pose
 * (SharedData.setOdometryWheelIMUPosition); the turret and shooter read it through SharedData.getAimPosition().
 */
public final class PosePredictor {

    private static final String TAG = "Odometry_Prediction";
    private static final long LOG_EVERY_MS = 50; // every tick would push older logs out
    private static long lastLogNanos = 0;

    private PosePredictor() {}

    /**
     * Odometry thread, every tick: both poses of one sample on one line, every LOG_EVERY_MS. predicted = null (switched off) logs as "off".
     * How good a prediction was: compare it with currentOdometryPosition on the line whose sampleMs is predictMs later.
     */
    public static void log(Position current, Position predicted, long sampleNanos) {
        if (!KLog.isDebug() || (sampleNanos - lastLogNanos) / 1e6 < LOG_EVERY_MS) return;
        lastLogNanos = sampleNanos;
        KLog.d(TAG, () -> logLine(current, predicted, sampleNanos));
    }

    static String logLine(Position current, Position predicted, long sampleNanos) {
        return String.format(Locale.US, "event=pose sampleMs=%.1f currentOdometryPosition=%s predictedOdometryPosition=%s predictMs=%.0f",
                sampleNanos / 1e6, text(current), predicted == null ? "off" : text(predicted), predicted == null ? 0 : OdometryConfig.PREDICTION_MS);
    }

    /** (x mm, y mm, heading deg), no spaces so it stays one field. */
    private static String text(Position p) {
        return String.format(Locale.US, "(%.1f,%.1f,%.2f)", p.getX(), p.getY(), Math.toDegrees(p.getTheta()));
    }

    /**
     * @param vx,vy field frame, mm/ms
     * @param omega rad/ms, clockwise positive like the heading
     * @return null if the velocity is not a number (two samples in the same ms), so the aim uses the real pose
     */
    public static Position predict(Position pose, double vx, double vy, double omega) {
        double ms = OdometryConfig.PREDICTION_MS;
        double sum = vx + vy + omega;
        if (Double.isNaN(sum) || Double.isInfinite(sum)) return null;
        return pose.add(new Velocity(vx * ms, vy * ms, omega * ms)); // add wraps the heading
    }
}
