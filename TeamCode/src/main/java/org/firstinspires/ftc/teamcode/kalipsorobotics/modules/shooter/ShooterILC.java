package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileReader;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.Writer;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.function.Supplier;

/**
 * Iterative learning for the flywheel's ball dip. Learning is offline (pythonScripts/shooter_ilc.py); the robot only
 * plays the learned profile back and logs.
 *
 * Playback (ShooterConfig.ILC_PLAYBACK): extra power u[bin] * kF * target for the bins after PushBall commands the
 * stopper open (markFeed), 20 ms per bin, so the flywheel is boosted ahead of the dip instead of PIDF reacting after it.
 * Profile: OdometryLog/ilc_profile.csv, rows "bin,u". Missing or bad file = all zeros.
 *   adb push next.csv /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/OdometryLog/ilc_profile.csv
 * Log (ShooterConfig.ILC_LOG): one row per loop to RobotLogs/ShooterILC_<date>.csv (HEADER).
 *   adb pull /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs/ ~/OdometryLog/
 */
public class ShooterILC {
    private static final String TAG = "Robot_ShooterILC";
    public static final String PROFILE_FILE = "ilc_profile.csv";
    public static final int BIN_MS = 20;
    public static final int DEFAULT_BINS = 80; // 1.6 s: a whole PushBall feed (100 ms open + 1000 ms feed) plus recovery
    public static final String HEADER =
            "t_ms,mode,target,rps,rawPower,power,voltage,msSinceFeed,volleyId,tagCount,tagSize";

    // Set by PushBall (markFeed) and ShooterILCTrainer; TeleOp leaves the tags at their defaults.
    private static long feedMs = -1;
    private static int volleyId = 0;
    private static String mode = "TELEOP";
    private static int tagCount = 0;
    private static String tagSize = "";

    private final double[] u;
    private final Supplier<Writer> openLog;
    private Writer log = null;
    private long lastRowMs = Long.MIN_VALUE;
    private long flushedFeedMs = -1;

    ShooterILC(double[] u, Supplier<Writer> openLog) {
        this.u = u;
        this.openLog = openLog;
        feedMs = -1;
        volleyId = 0;
    }

    /** Reads OdometryLog/ilc_profile.csv; the log file is only created on the first logged row. */
    public static ShooterILC load(OpModeUtilities opModeUtilities) {
        BufferedReader reader = null;
        try {
            reader = new KFileReader(PROFILE_FILE, opModeUtilities).getReader();
        } catch (RuntimeException e) { // missing file, or no SD card in the sim
            KLog.d(TAG, () -> "event=noProfile " + e.getMessage());
        }
        double[] u = parse(reader);
        return new ShooterILC(u, () -> new KFileWriter("ShooterILC", opModeUtilities).getWriter());
    }

    /** "bin,u" rows (header optional). null reader or any bad row = all zeros. */
    static double[] parse(BufferedReader reader) {
        if (reader == null) return new double[DEFAULT_BINS];
        List<double[]> rows = new ArrayList<>();
        int maxBin = -1;
        try {
            for (String line; (line = reader.readLine()) != null; ) {
                line = line.trim();
                if (line.isEmpty() || line.startsWith("bin")) continue;
                String[] p = line.split(",");
                int bin = Integer.parseInt(p[0].trim());
                if (bin < 0) throw new NumberFormatException("bin " + bin);
                rows.add(new double[]{bin, Double.parseDouble(p[1].trim())});
                maxBin = Math.max(maxBin, bin);
            }
            reader.close();
        } catch (IOException | RuntimeException e) {
            KLog.d(TAG, () -> "event=badProfile " + e);
            return new double[DEFAULT_BINS];
        }
        double[] u = new double[maxBin + 1];
        for (double[] r : rows) u[(int) r[0]] = r[1];
        KLog.d(TAG, () -> "event=profileLoaded bins=" + u.length);
        return u;
    }

    /** PushBall calls this when it commands the stopper open: the profile's time zero. */
    public static void markFeed() {
        markFeed(System.currentTimeMillis());
    }

    static void markFeed(long nowMs) {
        feedMs = nowMs;
        volleyId++;
    }

    public static void setMode(String newMode) {
        mode = newMode;
    }

    public static void setTag(int count, String size) {
        tagCount = count;
        tagSize = size;
    }

    public static int getVolleyId() {
        return volleyId;
    }

    public double correction(double targetRps, double kf) {
        return correction(targetRps, kf, System.currentTimeMillis());
    }

    double correction(double targetRps, double kf, long nowMs) {
        if (!ShooterConfig.ILC_PLAYBACK || feedMs < 0) return 0;
        long ms = nowMs - feedMs;
        if (ms < 0 || ms >= (long) u.length * BIN_MS) return 0;
        return MathFunctions.clamp(u[(int) (ms / BIN_MS)] * kf * targetRps,
                -ShooterConfig.ILC_MAX_POWER, ShooterConfig.ILC_MAX_POWER);
    }

    public void record(double target, double rps, double rawPower, double power, double voltage) {
        record(target, rps, rawPower, power, voltage, System.currentTimeMillis());
    }

    void record(double target, double rps, double rawPower, double power, double voltage, long nowMs) {
        if (!ShooterConfig.ILC_LOG || nowMs == lastRowMs) return; // holdTargetRPS + ShooterRun can both run in a loop
        lastRowMs = nowMs;
        long sinceFeed = feedMs < 0 ? -1 : nowMs - feedMs;
        try {
            if (log == null) {
                log = openLog.get();
                log.write(HEADER + "\n");
            }
            log.write(String.format(Locale.US, "%d,%s,%.2f,%.3f,%.4f,%.4f,%.3f,%d,%d,%d,%s\n",
                    nowMs, mode, target, rps, rawPower, power, voltage, sinceFeed, volleyId, tagCount, tagSize));
            // Flush once per volley, after its window: the data survives an OpMode that never closes the log.
            if (feedMs >= 0 && flushedFeedMs != feedMs && sinceFeed >= (long) u.length * BIN_MS) {
                flushedFeedMs = feedMs;
                log.flush();
            }
        } catch (IOException | RuntimeException e) {
            KLog.e(TAG, "event=logFailed", e);
            ShooterConfig.ILC_LOG = false; // don't retry the file every loop
        }
    }

    public void close() {
        if (log == null) return;
        try {
            log.close();
        } catch (IOException e) {
            KLog.e(TAG, "event=closeFailed", e);
        }
        log = null;
    }
}
