package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OdometryConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;

import java.io.IOException;
import java.io.Writer;
import java.util.Locale;
import java.util.function.Supplier;

/**
 * Predicted against current position, RPS and turret angle, for graphs: RobotLogs/AimLog_<date>.csv, one file per OpMode.
 * ./gradlew kloadFreshLogs copies it to the laptop. Columns: docs/shoot-on-the-move.md. On / off: OdometryConfig.AIM_LOG.
 * Written from TurretAutoAlign.update(), so it has a row whenever the turret is updated after START.
 */
class AimLog {
    private static final String TAG = "Robot_AimLog";
    static final String HEADER = "t_ms,predict_ms,current_x,current_y,current_heading_deg,predicted_x,predicted_y,predicted_heading_deg,"
            + "predicted_rps,current_rps,predicted_turret_deg,current_turret_deg,turret_running,sotm";
    private static final long MIN_GAP_MS = 20, FLUSH_MS = 500; // nobody closes the file when an OpMode ends

    private final Supplier<Writer> openLog;
    private Writer log = null;
    private boolean failed = false;
    private long lastRowMs = 0, lastFlushMs = 0;

    AimLog(Supplier<Writer> openLog) {
        this.openLog = openLog;
    }

    /** The file is only created on the first row. */
    AimLog(OpModeUtilities opModeUtilities) {
        this(() -> new KFileWriter("AimLog", opModeUtilities).getWriter());
    }

    /** predicted = null (prediction off): its three columns stay empty and predict_ms is 0. */
    void record(long nowMs, Position current, Position predicted, double targetRps, double rps,
                double targetTurretDeg, double turretDeg, boolean turretRunning, boolean sotm) {
        if (failed || nowMs - lastRowMs < MIN_GAP_MS) return;
        lastRowMs = nowMs;
        try {
            if (log == null) {
                log = openLog.get();
                log.write(HEADER + "\n");
            }
            log.write(String.format(Locale.US, "%d,%.0f,%s,%s,%.2f,%.2f,%.2f,%.2f,%d,%d\n",
                    nowMs, predicted == null ? 0 : OdometryConfig.PREDICTION_MS, columns(current), predicted == null ? ",," : columns(predicted),
                    targetRps, rps, targetTurretDeg, turretDeg, turretRunning ? 1 : 0, sotm ? 1 : 0));
            if (nowMs - lastFlushMs >= FLUSH_MS) {
                lastFlushMs = nowMs;
                log.flush();
            }
        } catch (IOException | RuntimeException e) {
            KLog.e(TAG, "event=logFailed", e);
            failed = true; // a log must never stop the turret, and don't retry the file every loop
        }
    }

    private static String columns(Position p) {
        return String.format(Locale.US, "%.1f,%.1f,%.2f", p.getX(), p.getY(), Math.toDegrees(p.getTheta()));
    }
}
