package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;

import java.io.IOException;
import java.io.Writer;
import java.util.ArrayDeque;
import java.util.Locale;
import java.util.function.Supplier;

/**
 * Flywheel log for checking ball dips. Turn on ShooterConfig.SHOT_LOG and shoot normally: every shooter loop goes to
 * RobotLogs/ShooterLog_<date>.csv, and each dip is one KLog line (adb logcat -d | grep event=dip).
 * Dips are found from the RPS alone, so it works with any transfer. Off = no file and no work.
 */
public class ShooterLog {
    private static final String TAG = "Robot_ShooterLog";
    static final String HEADER = "t_ms,interval_ms,target_rps,rps,raw_power,power,volts";
    private static final long FLUSH_MS = 2000;

    private final Supplier<Writer> openLog;
    private final DipDetector dips = new DipDetector();
    private Writer log = null;
    private long lastRowMs = -1;
    private long lastFlushMs = 0;

    ShooterLog(Supplier<Writer> openLog) {
        this.openLog = openLog;
    }

    /** The file is only created on the first logged row. */
    public ShooterLog(OpModeUtilities opModeUtilities) {
        this(() -> new KFileWriter("ShooterLog", opModeUtilities).getWriter());
    }

    public void record(double target, double rps, double rawPower, double power, double voltage) {
        if (ShooterConfig.SHOT_LOG) {
            record(target, rps, rawPower, power, voltage, System.currentTimeMillis());
        }
    }

    void record(double target, double rps, double rawPower, double power, double voltage, long nowMs) {
        if (!ShooterConfig.SHOT_LOG || nowMs == lastRowMs) return; // holdTargetRPS + ShooterRun can both run in a loop
        Dip dip = dips.update(nowMs, target, rps, power >= 0.999);
        if (dip != null) {
            KLog.d(TAG, dip::toString);
        }
        try {
            if (log == null) {
                log = openLog.get();
                log.write(HEADER + "\n");
            }
            log.write(String.format(Locale.US, "%d,%d,%.2f,%.3f,%.4f,%.4f,%.2f\n",
                    nowMs, lastRowMs < 0 ? 0 : nowMs - lastRowMs, target, rps, rawPower, power, voltage));
            // Nobody closes this file when an OpMode ends, so what matters is flushed as it happens.
            if (dip != null || nowMs - lastFlushMs >= FLUSH_MS) {
                lastFlushMs = nowMs;
                log.flush();
            }
        } catch (IOException | RuntimeException e) {
            KLog.e(TAG, "event=logFailed", e);
            ShooterConfig.SHOT_LOG = false; // don't retry the file every loop
        }
        lastRowMs = nowMs;
    }

    /** One ball's effect on the RPS. */
    static class Dip {
        long startMs, recoveryMs;
        /** Start to start; -1 = first dip. */
        long sinceLastDipMs;
        double targetRps, depthRps, fullPowerPct;

        @Override
        public String toString() {
            return String.format(Locale.US, "event=dip targetRps=%.1f depthRps=%.2f recoveryMs=%d sinceLastDipMs=%d fullPowerPct=%.0f",
                    targetRps, depthRps, recoveryMs, sinceLastDipMs, fullPowerPct);
        }
    }

    /**
     * Waits until the RPS sits at a steady target, then reports every drop below it once it has recovered. A moving target
     * is never a dip. The next ball arriving before the RPS recovers counts as the same, longer dip.
     */
    static class DipDetector {
        /** The hub reports RPS in 0.71 steps, new every 50 ms. */
        private static final double START_RPS = 1.0, STILL_LOW_RPS = 0.5, IN_TOLERANCE_RPS = 0.75;
        private static final long CONFIRM_MS = 60; // longer than one hub reading: a single bad one is not a dip
        private static final long HOLD_MS = 100;
        private static final long STEADY_MS = 200;
        private static final double STEADY_RPS = 0.5; // the target may wander this much and still be steady

        private final ArrayDeque<double[]> targets = new ArrayDeque<>(); // {ms, target} of the last STEADY_MS
        private boolean ready = false;
        private long insideSince = -1, lastDipMs = -1;
        private Dip dip = null;
        private boolean confirmed;
        private int loops, fullLoops;

        /** The dip that just ended, or null. */
        Dip update(long nowMs, double target, double rps, boolean fullPower) {
            double error = target - rps;
            boolean inside = Math.abs(error) <= IN_TOLERANCE_RPS;
            insideSince = !inside ? -1 : insideSince < 0 ? nowMs : insideSince;
            boolean held = insideSince >= 0 && nowMs - insideSince >= HOLD_MS;

            if (!steady(nowMs, target)) {
                ready = false;
                dip = null;
                return null;
            }
            if (dip == null) {
                if (ready && error >= START_RPS) {
                    dip = new Dip();
                    dip.startMs = nowMs;
                    dip.targetRps = target;
                    confirmed = false;
                    loops = fullLoops = 0;
                } else {
                    ready |= held;
                    return null;
                }
            }
            loops++;
            if (fullPower) fullLoops++;
            dip.depthRps = Math.max(dip.depthRps, error);
            if (!confirmed && nowMs - dip.startMs >= CONFIRM_MS) {
                if (error < STILL_LOW_RPS) {
                    dip = null; // snapped straight back: noise
                    return null;
                }
                confirmed = true;
            }
            if (!confirmed || !held) return null;

            Dip done = dip;
            dip = null;
            done.recoveryMs = insideSince - done.startMs;
            done.fullPowerPct = 100.0 * fullLoops / loops;
            done.sinceLastDipMs = lastDipMs < 0 ? -1 : done.startMs - lastDipMs;
            lastDipMs = done.startMs;
            return done;
        }

        private boolean steady(long nowMs, double target) {
            targets.addLast(new double[]{nowMs, target});
            while (nowMs - targets.peekFirst()[0] > STEADY_MS) targets.pollFirst();
            double min = target, max = target;
            for (double[] t : targets) {
                min = Math.min(min, t[1]);
                max = Math.max(max, t[1]);
            }
            return target > 0 && max - min <= STEADY_RPS;
        }
    }
}
