package org.firstinspires.ftc.teamcode.kalipsorobotics.utilities;

import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ConcurrentSkipListMap;

/**
 * Health of one OpModeUtilities thread: how fast it really runs, and whether it is stuck or dead.
 * Logs KLog (name)_Loop once a second; statusLine() has all of them for the driver station.
 */
public final class LoopMonitor {
    private static final double LOG_EVERY_MS = 1000;
    /** Slower than any normal pass. */
    private static final double STUCK_AFTER_MS = 500;
    private static final Map<String, LoopMonitor> THREADS = new ConcurrentSkipListMap<>();

    private final String name;
    private volatile long lastPassNanos = 0; // 0 = no pass yet
    private volatile double avgMs = Double.NaN;
    private volatile boolean dead = false;
    private long periodStartNanos, worstNanos;
    private int passes;
    private long lastErrorNanos;
    private int errorsSinceLog;

    /** Replaces the last OpMode's monitor of the same name. */
    LoopMonitor(String name) {
        this.name = name;
        THREADS.put(name, this);
    }

    private static double msSince(long nanos) {
        return (System.nanoTime() - nanos) / 1e6;
    }

    void passDone() {
        long now = System.nanoTime();
        if (lastPassNanos == 0) {
            periodStartNanos = now;
        } else {
            worstNanos = Math.max(worstNanos, now - lastPassNanos);
            passes++;
        }
        lastPassNanos = now;
        double periodMs = (now - periodStartNanos) / 1e6;
        if (periodMs < LOG_EVERY_MS) return;
        double avg = periodMs / passes, worstMs = worstNanos / 1e6;
        avgMs = avg;
        KLog.d(name + "_Loop", () -> String.format(Locale.US, "avgMs=%.1f worstMs=%.1f", avg, worstMs));
        periodStartNanos = now;
        worstNanos = 0;
        passes = 0;
    }

    /** Logs the first error, then at most one a second: a read that fails every pass would push everything else out of logcat. */
    void failed(Exception e) {
        errorsSinceLog++;
        if (lastErrorNanos != 0 && msSince(lastErrorNanos) < LOG_EVERY_MS) return;
        KLog.e("ExecutorService_Run", "event=error thread=" + name + " count=" + errorsSinceLog, e);
        lastErrorNanos = System.nanoTime();
        errorsSinceLog = 0;
    }

    /** Ended by something that is not an Exception (e.g. NoSuchMethodError after a bad push): it stays on the status line. */
    void died(Throwable t) {
        dead = true;
        KLog.e("ExecutorService_Run", () -> "event=died thread=" + name + " cause=" + t);
    }

    /** Ended normally. */
    void stopped() {
        if (!dead) THREADS.remove(name, this);
    }

    /** E.g. "Aim 31ms | AprilTag 12ms | BallCount STUCK 900ms | Odometry DEAD". */
    public static String statusLine() {
        StringBuilder line = new StringBuilder();
        for (LoopMonitor m : THREADS.values()) {
            if (line.length() > 0) line.append(" | ");
            line.append(m.name).append(' ').append(m.status());
        }
        return line.length() == 0 ? "none running" : line.toString();
    }

    private String status() {
        if (dead) return "DEAD";
        long last = lastPassNanos;
        if (last == 0) return "waiting";
        double ageMs = msSince(last);
        if (ageMs > STUCK_AFTER_MS) return String.format(Locale.US, "STUCK %.0fms", ageMs);
        return Double.isNaN(avgMs) ? "ok" : String.format(Locale.US, "%.0fms", avgMs);
    }
}
