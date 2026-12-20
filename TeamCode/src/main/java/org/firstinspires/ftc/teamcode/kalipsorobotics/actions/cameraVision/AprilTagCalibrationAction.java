package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightAprilTagCamera;

import org.json.JSONObject;

import java.io.File;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/**
 * Finds a Limelight exposure that sees all four of our alliance's Hive tags clearly, for the light in the room right
 * now (direct sun washes the image out, a dim gym leaves it too dark). Point the camera at our Hive tags and run it.
 *
 * How: it starts at the ORIGINAL value = the last save (newest exposure file), or the pipeline's own exposure if
 * there is no file.
 *   1. FIND one steady exposure: the original value, then alternating outward in STEP (10) steps: +10, -10, +20,
 *      -20 ... A side past MIN_EXPOSURE (0) or MAX_EXPOSURE (2000) is skipped; both sides past = nothing worked.
 *   2. UP EDGE: from there go up in EDGE_STEP (50) steps while it stays steady: the last steady one = top of the range.
 *   3. DOWN EDGE: same downwards: the last steady one = bottom of the range.
 *   4. MIDDLE: the exposure halfway between, rounded to STEP, checked once more. That is the answer: the furthest from
 *      both edges, so a little more or less light does not start the flicker. (The first steady exposure found can sit
 *      right on an edge, which is why it is not used.)
 * "Steady" at one exposure: wait SETTLE_MS for the camera, then within CHECK_MS see STABLE_FRAMES frames in a row
 * that each show the SAME tags of ours (at least TARGET_TAGS = 4, locked in at the first frame that has four). One
 * frame missing one of them starts the count over: that is flicker.
 *
 * The winner is set on the Limelight (not saved on it) and, if it differs from the last save, written to a NEW file on
 * the Control Hub (LimelightAprilTagCamera.saveExposureFile, /sdcard/FIRST/limelight/exposure_<date>_<time>.txt).
 * Every AprilTagDetectionAction loads the newest of those files at start; with none, the camera's own default is used.
 * If nothing works, no file is written and the exposure goes back to the original value.
 * ONLY exposure is ever changed: gain, black level and every other setting stay as they are.
 * Limelight HTTP calls run on a helper thread, so update() never blocks the loop.
 */
public class AprilTagCalibrationAction extends Action {
    public static final String TAG = "Vision_ExposureCal";

    public static double MIN_EXPOSURE = 0;      // the Limelight's exposure range is 0-2000 (its units)
    public static double MAX_EXPOSURE = 2000;
    public static double STEP = 10;             // up / down this much per try
    public static long SETTLE_MS = 300;         // after a change, before frames count
    public static long CHECK_MS = 6000;         // time one exposure gets: 100 frames is ~3.5 s at the Limelight's ~28 fps
    public static int TARGET_TAGS = 4;          // the four tags of one Cell
    public static int STABLE_FRAMES = 50;       // frames in a row with every tag = clear, not flickering (~1.8 s at 28 fps)
    public static double EDGE_STEP = 50;        // step while looking for the edges of the steady range

    private enum Mode { FIND, UP_EDGE, DOWN_EDGE, MIDDLE }

    private enum Phase { START, SET, SETTLE, CHECK, DONE }

    private final Limelight3A limelight;
    private final AllianceColor allianceColor;
    private final Set<Integer> ourTagIds = new HashSet<>();
    private final ExecutorService http = Executors.newSingleThreadExecutor();

    private Phase phase = Phase.START;
    private Future<?> pending;
    private long phaseStartMs, pendingDoneMs = -1;

    private volatile double original = Double.NaN; // where the search starts
    private volatile double current = Double.NaN;  // exposure being checked now
    private int tries = 0;                         // exposures tried after the original value (+10, -10, +20 ...)
    private Mode mode = Mode.FIND;
    private double found = Double.NaN;             // first steady exposure
    private double topSteady, bottomSteady;        // edges of the steady range so far
    private final Set<Integer> lockedIds = new HashSet<>(); // the tags that must be in every frame

    private double lastFrameTs = Double.NaN;
    private int stableRun, bestRun, mostTags;      // for the current exposure

    private final List<String> resultLines = new ArrayList<>();
    private volatile String status = "not started";
    private volatile String savedFile = null;
    private volatile double best = Double.NaN;
    private volatile boolean failed = false;

    public AprilTagCalibrationAction(Limelight3A limelight, AllianceColor allianceColor) {
        this.limelight = limelight;
        this.allianceColor = allianceColor;
        for (int id : AprilTagConfig.cellATagIds(allianceColor)) ourTagIds.add(id);
        for (int id : AprilTagConfig.cellBTagIds(allianceColor)) ourTagIds.add(id);
    }

    /** One line for telemetry: what it is doing right now. */
    public String getStatus() {
        return status;
    }

    /** Stop mid-run (OpMode ending, or turned off): ends the helper thread. The Limelight keeps its current exposure. */
    public void cancel() {
        http.shutdownNow();
        isDone = true;
        status = "stopped";
    }

    /** Exposure the Limelight is running right now (the one being checked), NaN before the first. */
    public double getCurrentExposure() {
        return current;
    }

    /** Exposure it picked, NaN until done (or if nothing worked). */
    public double getBestExposure() {
        return best;
    }

    public boolean hasFailed() {
        return failed;
    }

    /** File the result was written to (name only), null if none was written. */
    public String getSavedFile() {
        return savedFile;
    }

    /** The last exposures checked, newest last: "exposure  step  most tags  best steady run", steady ones marked with *. */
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
            status = "reading start value";
            // The original value: the last save, else what the pipeline runs (an HTTP call: helper thread).
            pending = http.submit(() -> {
                File latest = LimelightAprilTagCamera.latestExposureFile();
                double saved = latest == null ? Double.NaN : LimelightAprilTagCamera.readExposureFile(latest);
                if (Double.isNaN(saved)) {
                    LLResult r = limelight.getLatestResult();
                    int pipelineIndex = r == null ? 0 : r.getPipelineIndex();
                    JSONObject stored = new JSONObject(
                            LimelightAprilTagCamera.http("GET", "/pipeline-atindex?index=" + pipelineIndex, null));
                    saved = stored.optDouble(LimelightAprilTagCamera.EXPOSURE_KEY, MIN_EXPOSURE);
                }
                original = clamp(round1(saved));
                return null;
            });
        }

        switch (phase) {
            case START:
                if (!pending.isDone() || !sentOk()) break;
                log(() -> "event=start ourTags=" + ourTagIds + " original=" + original);
                current = original;
                phase = Phase.SET;
                break;

            case SET: {
                double exposure = current;
                pending = http.submit(() -> {
                    LimelightAprilTagCamera.setExposure(exposure);
                    return null;
                });
                pendingDoneMs = -1;
                phase = Phase.SETTLE;
                break;
            }

            case SETTLE:
                if (!pending.isDone()) break;
                if (pendingDoneMs < 0) {
                    pendingDoneMs = now;
                    if (!sentOk()) return;
                }
                if (now - pendingDoneMs < SETTLE_MS) break;
                stableRun = 0;
                bestRun = 0;
                mostTags = 0;
                lastFrameTs = Double.NaN;
                phaseStartMs = now;
                phase = Phase.CHECK;
                break;

            case CHECK: {
                LLResult r = limelight.getLatestResult();
                if (r != null && r.getTimestamp() != lastFrameTs) {
                    lastFrameTs = r.getTimestamp();
                    int ours = oursIn(r);
                    mostTags = Math.max(mostTags, ours);
                    // A dropped tag (or a stale frame) breaks the run: that is flicker.
                    stableRun = allLockedIn(r) ? stableRun + 1 : 0;
                    bestRun = Math.max(bestRun, stableRun);
                }
                status = String.format(Locale.US, "%s %.1f: %d/%d tags, steady %d/%d", direction(), current,
                        mostTags, TARGET_TAGS, stableRun, STABLE_FRAMES);
                if (stableRun >= STABLE_FRAMES) {
                    record(true);
                    onSteady();
                } else if (now - phaseStartMs > CHECK_MS) {
                    record(false);
                    onFlicker();
                }
                break;
            }

            case DONE:
                if (!pending.isDone()) break;
                sentOk();
                http.shutdown();
                isDone = true;
                break;
        }
    }

    /** The current exposure held steady: what to check next. */
    private void onSteady() {
        switch (mode) {
            case FIND: // found one: now find the top of the steady range
                found = current;
                topSteady = current;
                bottomSteady = current;
                log(() -> "event=found exposure=" + found + " -> edges");
                mode = Mode.UP_EDGE;
                stepUpEdge();
                break;
            case UP_EDGE:
                topSteady = current;
                stepUpEdge();
                break;
            case DOWN_EDGE:
                bottomSteady = current;
                stepDownEdge();
                break;
            case MIDDLE:
                succeed();
                break;
        }
    }

    /** The current exposure flickered: what to check next. */
    private void onFlicker() {
        switch (mode) {
            case FIND:
                nextFind();
                break;
            case UP_EDGE: // past the top
                mode = Mode.DOWN_EDGE;
                current = found;
                stepDownEdge();
                break;
            case DOWN_EDGE: // past the bottom
                goToMiddle();
                break;
            case MIDDLE: // the light changed while searching: start over from the original value
                log(() -> "event=middleFlickers exposure=" + current + " -> search again");
                mode = Mode.FIND;
                tries = 0;
                current = original;
                phase = Phase.SET;
                break;
        }
    }

    private void stepUpEdge() {
        double up = round1(current + EDGE_STEP);
        if (up > MAX_EXPOSURE) { // top of the whole range is steady
            mode = Mode.DOWN_EDGE;
            current = found;
            stepDownEdge();
            return;
        }
        current = up;
        phase = Phase.SET;
    }

    private void stepDownEdge() {
        double down = round1(current - EDGE_STEP);
        if (down < MIN_EXPOSURE) { // bottom of the whole range is steady
            goToMiddle();
            return;
        }
        current = down;
        phase = Phase.SET;
    }

    /** Halfway between the steady edges, on the STEP grid: checked once more, then kept. */
    private void goToMiddle() {
        double middle = round1(Math.round((topSteady + bottomSteady) / 2 / STEP) * STEP);
        log(() -> "event=range bottom=" + bottomSteady + " top=" + topSteady + " middle=" + middle);
        mode = Mode.MIDDLE;
        current = middle;
        phase = Phase.SET;
    }

    /** FIND: the next one outward from the original value (+10, -10, +20, -20 ...). */
    private void nextFind() {
        while (true) {
            tries++;
            double offset = ((tries + 1) / 2) * STEP;     // 10, 10, 20, 20, 30, 30 ...
            if (original + offset > MAX_EXPOSURE && original - offset < MIN_EXPOSURE) break; // both ends reached
            double candidate = round1(tries % 2 == 1 ? original + offset : original - offset);
            if (candidate >= MIN_EXPOSURE && candidate <= MAX_EXPOSURE) {
                current = candidate;
                phase = Phase.SET;
                return;
            }
        }
        giveUp();
    }

    /** Every locked tag is in this frame (locks in our tags the first time a frame has TARGET_TAGS of them). */
    private boolean allLockedIn(LLResult r) {
        if (!r.isValid() || r.getStaleness() > AprilTagConfig.MAX_LIMELIGHT_STALENESS_MS) return false;
        Set<Integer> here = new HashSet<>();
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            if (ourTagIds.contains(f.getFiducialId())) here.add(f.getFiducialId());
        }
        if (lockedIds.isEmpty()) {
            if (here.size() < TARGET_TAGS) return false;
            lockedIds.addAll(here);
            log(() -> "event=lockedTags ids=" + lockedIds);
        }
        return here.containsAll(lockedIds);
    }

    /** The middle of the steady range held steady: keep it, and save it if it is new. */
    private void succeed() {
        best = current;
        double chosen = best;
        double bottom = bottomSteady, top = topSteady;
        log(() -> String.format(Locale.US, "event=done exposure=%.1f steadyRange=%.1f-%.1f original=%.1f", chosen,
                bottom, top, original));
        String note = String.format(Locale.US, "alliance=%s steadyRange=%.1f-%.1f tags=%s steadyFrames=%d",
                allianceColor, bottom, top, lockedIds, STABLE_FRAMES);
        status = String.format(Locale.US, "DONE: %.1f, saving", chosen);
        pending = http.submit(() -> {
            // Only a NEW answer gets a new file.
            File latest = LimelightAprilTagCamera.latestExposureFile();
            double before = latest == null ? Double.NaN : LimelightAprilTagCamera.readExposureFile(latest);
            if (!Double.isNaN(before) && Math.abs(before - chosen) < STEP / 2) {
                status = String.format(Locale.US, "DONE: %.1f (same as saved)", chosen);
                return null;
            }
            savedFile = LimelightAprilTagCamera.saveExposureFile(chosen, note).getName();
            status = String.format(Locale.US, "DONE: %.1f saved", chosen);
            log(() -> "event=saved file=" + savedFile);
            return null;
        });
        phase = Phase.DONE;
    }

    /** Nothing worked up or down: back to the original exposure, no file written. */
    private void giveUp() {
        failed = true;
        status = String.format(Locale.US, "FAILED: no exposure shows %d tags steady, back to %.1f", TARGET_TAGS, original);
        double back = original;
        pending = http.submit(() -> {
            LimelightAprilTagCamera.setExposure(back);
            return null;
        });
        current = original;
        log(() -> "event=failed reason=nothing steady up or down");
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
            isDone = true;
            return false;
        }
    }

    /** Our alliance's tags in one result, capped at TARGET_TAGS; 0 for an invalid or stale result. */
    private int oursIn(LLResult r) {
        if (!r.isValid() || r.getStaleness() > AprilTagConfig.MAX_LIMELIGHT_STALENESS_MS) return 0;
        int ours = 0;
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) if (ourTagIds.contains(f.getFiducialId())) ours++;
        return Math.min(ours, TARGET_TAGS);
    }

    private String direction() {
        switch (mode) {
            case UP_EDGE: return "top";
            case DOWN_EDGE: return "bottom";
            case MIDDLE: return "middle";
            default: return current == original ? "start" : current > original ? "up" : "down";
        }
    }

    /** Keep the last 8 exposures checked for telemetry, and log each one. */
    private void record(boolean won) {
        String dir = direction();
        String line = String.format(Locale.US, "%s%7.1f %-6s %d/%d %3d", won ? "*" : " ", current, dir,
                mostTags, TARGET_TAGS, bestRun);
        synchronized (resultLines) {
            resultLines.add(line);
            while (resultLines.size() > 8) resultLines.remove(0);
        }
        double e = current;
        int tags = mostTags, run = bestRun;
        log(() -> String.format(Locale.US, "event=checked exposure=%.1f dir=%s mostTags=%d bestSteadyRun=%d won=%b",
                e, dir, tags, run, won));
    }

    /**
     * Always written to logcat (tag Vision_ExposureCal), unlike KLog, which is off unless KLog.DEBUG: a calibration
     * is rare and its log is how to tell why a run failed. adb logcat -s Vision_ExposureCal
     */
    private static void log(java.util.function.Supplier<String> message) {
        android.util.Log.i(TAG, message.get());
    }

    private static double clamp(double v) {
        return Math.max(MIN_EXPOSURE, Math.min(MAX_EXPOSURE, v));
    }

    private static double round1(double v) {
        return Math.round(v * 10) / 10.0;
    }
}
