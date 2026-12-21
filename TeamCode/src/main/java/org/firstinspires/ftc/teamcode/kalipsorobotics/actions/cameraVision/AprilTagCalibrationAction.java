package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision;

import android.graphics.Bitmap;
import android.graphics.Color;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightAprilTagCamera;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightStreamSource;

import org.json.JSONObject;

import java.io.File;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/**
 * Tunes the Limelight's exposure and gain (black level is kept) for the Hive tags, in ~15 s. Point the camera at
 * the Hive tags and run it.
 *
 * Each setting gets two numbers:
 *   - SCORE: the average number of OUR alliance's tags detected per frame over MEASURE_FRAMES frames (a frame with
 *     no result counts 0, so flicker lowers it). Only our tags: at a blown-out exposure, far tags of the other
 *     alliance / other Hive pop out of dark corners and made a washed-out image score best (2026-12-20).
 *   - CLIPPED %: share of pure-white pixels in the Limelight video (same measure as AprilTagDetectionTest).
 * Picking (choose()):
 *   1. a setting over MAX_CLIPPED_PCT is out (washed out), unless every setting is (then the least clipped wins);
 *   2. of the rest, every setting within GOOD_ENOUGH (85 %) of the best score is "good";
 *   3. of the good ones, the DARKEST (lowest exposure x gain) wins: least motion blur, least washed out.
 *   Why not just "most tags": the brightest setting always won, and it was washed out and blurry.
 *
 * 0. KEEP: the saved settings are set and measured first; if they average SAVED_GOOD_SCORE of our tags per frame
 *    and are not washed out, they are kept and it is done (no search). Otherwise the search below runs.
 * Steps (each setting: set it, wait until the image is steady (imageSettled), measure):
 *   1. SAVED: the saved settings (newest file, else the pipeline), over SAVED_FRAMES (a longer, fairer look).
 *   2. COARSE: exposure COARSE_EXPOSURES at the saved gain.
 *   3. FINE: the current pick's exposure x0.75 and x1.3.
 *   4. GAIN: the current pick with gain x0.6 and x1.5.
 *   5. DONE: choose() over everything measured. A new file is written only if the pick is not the saved setting.
 *      Best score under MIN_SCORE = failed, the saved settings go back.
 * Setting names come from the pipeline itself (LimelightAprilTagCamera.gainKey): on ours gain is "lcgain".
 * Black level is never changed (forcing 0 broke detection on ours; the pipeline has 10).
 * Limelight HTTP calls run on a helper thread, so update() never blocks the loop.
 * Log: adb logcat -s Vision_ExposureCal (one line per setting).
 */
public class AprilTagCalibrationAction extends Action {
    public static final String TAG = "Vision_ExposureCal";

    public static double[] COARSE_EXPOSURES = {100, 200, 400, 800, 1400, 2000}; // Limelight units: 0.01 ms (200 = 2 ms)
    public static double MAX_EXPOSURE = 2000;
    public static double MIN_EXPOSURE = 10;
    public static double DEFAULT_GAIN = 24;      // gain if nothing is saved ("lcgain" units)
    public static long SETTLE_MIN_MS = 500;      // after a change: at least this long, then...
    public static long SETTLE_MAX_MS = 3000;     // ...until the image is steady, at most this long
    public static int SETTLE_STEADY_FRAMES = 4;  // video frames in a row whose brightness...
    public static double SETTLE_STEADY_PCT = 2;  // ...stays within this many % = the new setting is really on
                                                 // (a fixed 700 ms was not enough: on 2026-12-20 exposure 100
                                                 // measured as bright as 2000, the setting before it)
    public static int MEASURE_FRAMES = 15;       // frames scored per setting (~0.5 s at ~28 fps)
    public static int SAVED_FRAMES = 40;         // frames for the saved settings
    public static long CHECK_MS = 4000;          // backup: a setting gets at most this long if frames stop coming
    public static double MAX_CLIPPED_PCT = 25;   // more pure-white pixels than this = washed out, cannot win
    public static double GOOD_ENOUGH = 0.85;     // within this share of the best score = good (then darkest wins)
    public static double MIN_SCORE = 0.5;        // best average tags per frame below this = failed
    // TARGET TAG mode (a Cell picked: red A 34, red B 33, blue A 42, blue B 41): the score of a setting is the share of
    // frames that show that ONE tag (0..1). These replace GOOD_ENOUGH / MIN_SCORE / SAVED_GOOD_SCORE in that mode.
    public static double TARGET_SAVED_GOOD = 0.95; // saved settings show the target tag in 95 % of frames = keep them
    public static double TARGET_GOOD_ENOUGH = 0.95; // within this share of the best = good (then darkest wins)
    public static double TARGET_MIN_SCORE = 0.8;  // best setting shows the target tag in under 80 % of frames = failed
    public static double SAVED_GOOD_SCORE = 2.0; // saved settings averaging this many of our tags per frame (and not
                                                 // washed out) are kept as they are: no search, done in ~3 s

    private enum Stage { SAVED, COARSE, FINE, GAIN }

    private enum Phase { START, SET, SETTLE, MEASURE, DONE }

    /** One measured setting. */
    private static final class Measured {
        final double exposure, gain, score, clippedPct, brightPct;
        final boolean saved;

        Measured(double exposure, double gain, double score, double clippedPct, double brightPct, boolean saved) {
            this.exposure = exposure;
            this.gain = gain;
            this.score = score;
            this.clippedPct = clippedPct;
            this.brightPct = brightPct;
            this.saved = saved;
        }

        double light() {
            return exposure * gain; // image brightness is about exposure x gain
        }

        boolean washedOut() {
            return !Double.isNaN(clippedPct) && clippedPct > MAX_CLIPPED_PCT;
        }
    }

    private final Limelight3A limelight;
    private final AllianceColor allianceColor;
    private final Set<Integer> ourTagIds = new HashSet<>();
    private int targetTagId = -1; // > 0 = TARGET TAG mode: only this tag counts, and it must be seen
    private final ExecutorService http = Executors.newSingleThreadExecutor();
    private LimelightStreamSource video = null;   // the Limelight's video, for clipped % (opened at start, closed at the end)

    private Phase phase = Phase.START;
    private Future<?> pending;
    private long phaseStartMs, pendingDoneMs = -1;

    // What was running before (the last save, else the pipeline): put back if nothing is good.
    private volatile double originalExposure = Double.NaN, originalGain = Double.NaN, originalBlack = Double.NaN;
    private volatile String loadedFrom = "pipeline"; // where the saved settings came from (file name, or the pipeline)

    private Stage stage = Stage.SAVED;
    private final Deque<double[]> toTry = new ArrayDeque<>(); // {exposure, gain} still to measure in this stage
    private final List<Measured> measured = new ArrayList<>();
    private volatile double exposure = Double.NaN;            // being measured now
    private volatile double gain = Double.NaN;

    // Current measurement
    private double lastFrameTs = Double.NaN;
    private int frames, framesWanted, tagSum, emptyFrames, mostTags;
    private Bitmap lastVideoFrame = null;
    private final List<Double> settleBright = new ArrayList<>(); // brightness of the video frames since the change
    private int videoFrames;
    private double clippedSum, brightSum;

    private final List<String> resultLines = new ArrayList<>();
    private volatile String status = "not started";
    private volatile String savedFile = null;
    private volatile double bestExposure = Double.NaN, bestGain = Double.NaN;
    private volatile boolean failed = false;

    public AprilTagCalibrationAction(Limelight3A limelight, AllianceColor allianceColor) {
        this.limelight = limelight;
        this.allianceColor = allianceColor;
        for (int id : AprilTagConfig.cellATagIds(allianceColor)) ourTagIds.add(id);
        for (int id : AprilTagConfig.cellBTagIds(allianceColor)) ourTagIds.add(id);
    }

    /**
     * TARGET TAG mode: the calibration's only goal is that this one tag is seen (every frame, if possible).
     * Each setting's score = share of frames with the tag; the darkest setting that shows it about as often as the
     * best one wins. Use HiveStateDetectionAction.upCheckTagId(cell, alliance) for the Cell's tag.
     */
    public AprilTagCalibrationAction(Limelight3A limelight, AllianceColor allianceColor, int targetTagId) {
        this(limelight, allianceColor);
        this.targetTagId = targetTagId;
        ourTagIds.clear();
        ourTagIds.add(targetTagId);
    }

    private boolean targetMode() { return targetTagId > 0; }
    private double goodEnough() { return targetMode() ? TARGET_GOOD_ENOUGH : GOOD_ENOUGH; }
    private double minScore() { return targetMode() ? TARGET_MIN_SCORE : MIN_SCORE; }
    private double savedGoodScore() { return targetMode() ? TARGET_SAVED_GOOD : SAVED_GOOD_SCORE; }

    /**
     * TARGET TAG mode for one Cell: the target is that Cell's OUTERMOST tag (manual Figure 9-17, the tag nearest the
     * alliance's own wall), the same tag the Hive up check uses:
     *   red A 34, red B 33, blue A 42, blue B 41.
     */
    public AprilTagCalibrationAction(Limelight3A limelight, AllianceColor allianceColor, HiveStateDetectionAction.Cell cell) {
        this(limelight, allianceColor, HiveStateDetectionAction.upCheckTagId(cell, allianceColor));
    }

    /** One line for telemetry: what it is doing right now. */
    public String getStatus() {
        return status;
    }

    /** Stop mid-run (OpMode ending, or turned off): ends the helper thread. The Limelight keeps its current settings. */
    public void cancel() {
        http.shutdownNow();
        closeVideo();
        isDone = true;
        status = "stopped";
    }

    /** Exposure the Limelight is running right now (the one being measured), NaN before the first. */
    public double getCurrentExposure() {
        return exposure;
    }

    /** Exposure it picked, NaN until done (or if nothing worked). */
    public double getBestExposure() {
        return bestExposure;
    }

    /** Gain it picked, NaN until done (or if nothing worked). */
    public double getBestGain() {
        return bestGain;
    }

    public boolean hasFailed() {
        return failed;
    }

    /** File the result was written to (name only), null if none was written. */
    public String getSavedFile() {
        return savedFile;
    }

    /** The last settings measured, newest last: "exposure gain stage tags/frame clipped%", washed out marked with W. */
    public List<String> getResultLines() {
        synchronized (resultLines) {
            return new ArrayList<>(resultLines);
        }
    }

    @Override
    protected void update() {
        if (isDone) return;
        long now = System.currentTimeMillis();
        if (!hasStarted) {
            hasStarted = true;
            status = "reading start values";
            video = new LimelightStreamSource();
            // What runs now: the last save, else the pipeline's own values (HTTP: helper thread).
            pending = http.submit(() -> {
                JSONObject pipeline = LimelightAprilTagCamera.readPipeline();
                String gainKey = LimelightAprilTagCamera.gainKey();
                String blackKey = LimelightAprilTagCamera.blackKey();
                File latest = LimelightAprilTagCamera.latestExposureFile();
                if (latest != null) loadedFrom = latest.getName();
                originalExposure = latest == null ? Double.NaN : LimelightAprilTagCamera.readExposureFile(latest);
                originalGain = latest == null ? Double.NaN : LimelightAprilTagCamera.readFileSetting(latest, "gain");
                originalBlack = latest == null ? Double.NaN : LimelightAprilTagCamera.readFileSetting(latest, "black");
                if (Double.isNaN(originalExposure)) originalExposure = pipeline.optDouble(LimelightAprilTagCamera.EXPOSURE_KEY, Double.NaN);
                if (Double.isNaN(originalGain) && gainKey != null) originalGain = pipeline.optDouble(gainKey, Double.NaN);
                if (Double.isNaN(originalBlack) && blackKey != null) originalBlack = pipeline.optDouble(blackKey, Double.NaN);
                return null;
            });
        }

        switch (phase) {
            case START:
                if (!pending.isDone() || !sentOk()) break;
                log(() -> String.format(Locale.US, "event=start ourTags=%s saved exposure=%.0f gain=%.1f black=%.1f from=%s",
                        ourTagIds, originalExposure, originalGain, originalBlack, loadedFrom));
                if (!Double.isNaN(originalExposure)) {
                    stage = Stage.SAVED;
                    toTry.add(new double[]{originalExposure, savedGain()});
                } else {
                    startCoarse();
                }
                nextSetting();
                break;

            case SET: {
                double e = exposure, g = gain, b = originalBlack; // black level is kept as it is
                pending = http.submit(() -> {
                    LimelightAprilTagCamera.setCameraSettings(e, g, b);
                    return null;
                });
                pendingDoneMs = -1;
                settleBright.clear();
                phase = Phase.SETTLE;
                break;
            }

            case SETTLE:
                if (!pending.isDone()) break;
                if (pendingDoneMs < 0) {
                    pendingDoneMs = now;
                    if (!sentOk()) return;
                }
                if (!imageSettled(now - pendingDoneMs)) break;
                frames = 0;
                tagSum = 0;
                emptyFrames = 0;
                mostTags = 0;
                videoFrames = 0;
                clippedSum = 0;
                brightSum = 0;
                lastVideoFrame = video == null ? null : video.getLatestFrame(); // only frames after this one count
                framesWanted = stage == Stage.SAVED ? SAVED_FRAMES : MEASURE_FRAMES;
                lastFrameTs = Double.NaN;
                phaseStartMs = now;
                phase = Phase.MEASURE;
                break;

            case MEASURE: {
                LLResult r = limelight.getLatestResult();
                if (r != null && r.getTimestamp() != lastFrameTs) {
                    lastFrameTs = r.getTimestamp();
                    frames++;
                    int tags = ourTagsIn(r);
                    tagSum += tags;
                    mostTags = Math.max(mostTags, tags);
                }
                measureVideo();
                double avg = frames == 0 ? 0 : (double) tagSum / frames;
                double clipped = videoFrames == 0 ? Double.NaN : clippedSum / videoFrames;
                // e.g. "coarse 400 g58: 2.4/f clip 8%" (fits one Driver Station line)
                status = String.format(Locale.US, "%s %.0f g%.0f: %.1f/f clip %s", stageName(), exposure, gain, avg,
                        Double.isNaN(clipped) ? "?" : String.format(Locale.US, "%.0f%%", clipped));
                if (frames >= framesWanted || now - phaseStartMs > CHECK_MS) {
                    record(avg);
                    nextSetting();
                }
                break;
            }

            case DONE:
                if (!pending.isDone()) break;
                sentOk();
                http.shutdown();
                closeVideo();
                isDone = true;
                break;
        }
    }

    /**
     * True once the new setting is really on: SETTLE_MIN_MS passed and the last SETTLE_STEADY_FRAMES video frames
     * have about the same brightness; or SETTLE_MAX_MS passed (no video, or a scene that keeps changing).
     */
    private boolean imageSettled(long sinceChangeMs) {
        if (sinceChangeMs >= SETTLE_MAX_MS) {
            double e = exposure, g = gain;
            log(() -> String.format(Locale.US, "event=settleTimeout exposure=%.0f gain=%.1f videoFrames=%d", e, g, settleBright.size()));
            return true;
        }
        if (video != null) {
            Bitmap frame = video.getLatestFrame();
            if (frame != null && frame != lastVideoFrame) {
                lastVideoFrame = frame;
                settleBright.add(brightAndClipped(frame)[0]);
            }
        }
        if (sinceChangeMs < SETTLE_MIN_MS || settleBright.size() < SETTLE_STEADY_FRAMES) return false;
        double lo = Double.MAX_VALUE, hi = -Double.MAX_VALUE;
        for (int i = settleBright.size() - SETTLE_STEADY_FRAMES; i < settleBright.size(); i++) {
            lo = Math.min(lo, settleBright.get(i));
            hi = Math.max(hi, settleBright.get(i));
        }
        return hi - lo <= SETTLE_STEADY_PCT;
    }

    /** {brightness %, clipped %} of one frame, from a 40 x 30 grid of samples. */
    private static double[] brightAndClipped(Bitmap frame) {
        int n = 0, clipped = 0;
        long sum = 0;
        for (int gy = 0; gy < 30; gy++) {
            for (int gx = 0; gx < 40; gx++) {
                int c = frame.getPixel(gx * (frame.getWidth() - 1) / 39, gy * (frame.getHeight() - 1) / 29);
                int luma = (Color.red(c) * 299 + Color.green(c) * 587 + Color.blue(c) * 114) / 1000;
                sum += luma;
                if (luma >= 250) clipped++;
                n++;
            }
        }
        return new double[]{sum * 100.0 / (255.0 * n), clipped * 100.0 / n};
    }

    /** Add the newest video frame (if it is new) to the clipped / brightness averages. */
    private void measureVideo() {
        if (video == null) return;
        Bitmap frame = video.getLatestFrame();
        if (frame == null || frame == lastVideoFrame) return;
        lastVideoFrame = frame;
        double[] bc = brightAndClipped(frame);
        brightSum += bc[0];
        clippedSum += bc[1];
        videoFrames++;
    }

    /** One setting measured: keep it and log it. */
    private void record(double avg) {
        double clipped = videoFrames == 0 ? Double.NaN : clippedSum / videoFrames;
        double bright = videoFrames == 0 ? Double.NaN : brightSum / videoFrames;
        Measured m = new Measured(exposure, gain, avg, clipped, bright, stage == Stage.SAVED);
        measured.add(m);
        String name = stageName();
        String line = String.format(Locale.US, "%s%5.0f %5.1f %-6s %.2f %3.0f%%", m.washedOut() ? "W" : " ", exposure, gain,
                name, avg, Double.isNaN(clipped) ? -1 : clipped);
        synchronized (resultLines) {
            resultLines.add(line);
            while (resultLines.size() > 8) resultLines.remove(0);
        }
        double e = exposure, g = gain;
        int n = frames, empty = emptyFrames, most = mostTags, vf = videoFrames;
        log(() -> String.format(Locale.US, "event=measured stage=%s exposure=%.0f gain=%.1f avgOurTags=%.2f mostTags=%d"
                        + " frames=%d emptyFrames=%d clippedPct=%.1f brightPct=%.1f videoFrames=%d washedOut=%b",
                name, e, g, avg, most, n, empty, clipped, bright, vf, m.washedOut()));
    }

    /**
     * The pick so far: washed-out settings out (unless all are), then of those within GOOD_ENOUGH of the best
     * score, the darkest. Null if nothing is measured.
     */
    private Measured choose() {
        List<Measured> pool = new ArrayList<>();
        for (Measured m : measured) if (!m.washedOut()) pool.add(m);
        if (pool.isEmpty()) { // everything washed out: the least clipped
            Measured least = null;
            for (Measured m : measured) if (least == null || m.clippedPct < least.clippedPct) least = m;
            return least;
        }
        double best = 0;
        for (Measured m : pool) best = Math.max(best, m.score);
        Measured pick = null;
        for (Measured m : pool) {
            if (m.score < goodEnough() * best) continue;
            if (pick == null || m.light() < pick.light()) pick = m;
        }
        return pick;
    }

    /** The next setting of this stage, or plan the next stage, or finish. */
    private void nextSetting() {
        while (toTry.isEmpty()) {
            Measured pick = choose();
            switch (stage) {
                case SAVED: {
                    // The saved settings were just set on the Limelight and measured: good enough = keep them, done.
                    Measured saved = measured.isEmpty() ? null : measured.get(0);
                    if (saved != null && !saved.washedOut() && saved.score >= savedGoodScore()) {
                        log(() -> String.format(Locale.US, "event=savedGood avgOurTags=%.2f clippedPct=%.1f -> keep them, no search",
                                saved.score, saved.clippedPct));
                        finish(saved);
                        return;
                    }
                    String why = saved == null ? "none" : saved.washedOut() ? "washed out" : "too few tags";
                    log(() -> "event=savedNotGood reason=" + why + " -> calibrate");
                    startCoarse();
                    break;
                }
                case COARSE:
                    stage = Stage.FINE;
                    if (pick == null) break;
                    addSetting(Math.round(pick.exposure * 0.75), pick.gain);
                    addSetting(Math.round(pick.exposure * 1.3), pick.gain);
                    break;
                case FINE:
                    stage = Stage.GAIN;
                    if (pick == null) break;
                    addSetting(pick.exposure, Math.round(pick.gain * 0.6 * 10) / 10.0);
                    addSetting(pick.exposure, Math.round(pick.gain * 1.5 * 10) / 10.0);
                    break;
                case GAIN:
                    finish(pick);
                    return;
            }
        }
        double[] next = toTry.poll();
        exposure = next[0];
        gain = next[1];
        phase = Phase.SET;
    }

    private double savedGain() {
        return Double.isNaN(originalGain) ? DEFAULT_GAIN : originalGain;
    }

    private void startCoarse() {
        stage = Stage.COARSE;
        for (double e : COARSE_EXPOSURES) addSetting(e, savedGain());
    }

    /** Queue a setting (exposure clamped) unless it was measured already. */
    private void addSetting(double e, double g) {
        double exp = Math.max(MIN_EXPOSURE, Math.min(MAX_EXPOSURE, e));
        for (Measured m : measured) if (m.exposure == exp && m.gain == g) return;
        toTry.add(new double[]{exp, g});
    }

    /** Use the pick; save it only if it is not the saved setting. */
    private void finish(Measured pick) {
        if (pick == null || pick.score < minScore()) {
            giveUp(pick == null ? 0 : pick.score);
            return;
        }
        double fe = pick.exposure, fg = pick.gain, black = originalBlack, score = pick.score, clipped = pick.clippedPct;
        boolean isNew = !pick.saved;
        bestExposure = fe;
        bestGain = fg;
        exposure = fe;
        gain = fg;
        log(() -> String.format(Locale.US, "event=done exposure=%.0f gain=%.1f black=%.1f avgOurTags=%.2f clippedPct=%.1f new=%b",
                fe, fg, black, score, clipped, isNew));
        String note = targetMode()
                ? String.format(Locale.US, "alliance=%s targetTag=%d targetSeenShare=%.2f clippedPct=%.1f", allianceColor, targetTagId, score, clipped)
                : String.format(Locale.US, "alliance=%s avgOurTagsPerFrame=%.2f clippedPct=%.1f", allianceColor, score, clipped);
        status = String.format(Locale.US, "DONE: exp %.0f g%.0f %.1f/f clip %.0f%%%s", fe, fg, score,
                Double.isNaN(clipped) ? -1 : clipped, isNew ? " saving" : " (kept saved)");
        pending = http.submit(() -> {
            LimelightAprilTagCamera.setCameraSettings(fe, fg, black);
            if (isNew) {
                savedFile = LimelightAprilTagCamera.saveCameraFile(fe, fg, black, note).getName();
                status = String.format(Locale.US, "DONE: exp %.0f g%.0f %.1f/f saved", fe, fg, score);
                log(() -> "event=saved file=" + savedFile);
            }
            return null;
        });
        phase = Phase.DONE;
    }

    /** Our tags were not seen well at any setting: back to the original settings, no file written. */
    private void giveUp(double bestScore) {
        failed = true;
        status = String.format(Locale.US, "FAILED: best %.1f tags/frame, camera on our tags?", bestScore);
        double e = originalExposure, g = originalGain, b = originalBlack;
        pending = http.submit(() -> {
            LimelightAprilTagCamera.setCameraSettings(e, g, b);
            return null;
        });
        exposure = originalExposure;
        gain = originalGain;
        log(() -> "event=failed reason=bestScore " + bestScore + " < " + minScore());
        phase = Phase.DONE;
    }

    /** False (and the action ends) if the last request failed (no Limelight, or the file could not be written). */
    private boolean sentOk() {
        try {
            pending.get();
            return true;
        } catch (Exception e) {
            failed = true;
            status = "FAILED: " + (e.getCause() != null ? e.getCause().getMessage() : e.getMessage());
            log(() -> "event=failed reason=http " + e);
            http.shutdown();
            closeVideo();
            isDone = true;
            return false;
        }
    }

    private void closeVideo() {
        if (video != null) video.close();
        video = null;
    }

    /** Our alliance's tags in one result, 0 for an invalid or stale result. */
    private int ourTagsIn(LLResult r) {
        if (!r.isValid() || r.getStaleness() > AprilTagConfig.MAX_LIMELIGHT_STALENESS_MS) {
            emptyFrames++;
            return 0;
        }
        Set<Integer> here = new HashSet<>();
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            if (ourTagIds.contains(f.getFiducialId())) here.add(f.getFiducialId());
        }
        return here.size();
    }

    private String stageName() {
        switch (stage) {
            case SAVED: return "saved";
            case COARSE: return "coarse";
            case FINE: return "fine";
            default: return "gain";
        }
    }

    /**
     * Always written to logcat (tag Vision_ExposureCal), unlike KLog, which is off unless KLog.DEBUG: a calibration
     * is rare and its log is how to tell why a run failed. adb logcat -s Vision_ExposureCal
     */
    private static void log(java.util.function.Supplier<String> message) {
        android.util.Log.i(TAG, message.get());
    }
}
