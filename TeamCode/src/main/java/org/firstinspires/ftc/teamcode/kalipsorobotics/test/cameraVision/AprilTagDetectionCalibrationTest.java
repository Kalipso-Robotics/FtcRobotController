package org.firstinspires.ftc.teamcode.kalipsorobotics.test.cameraVision;

import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamServer;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.AprilTagCalibrationAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightAprilTagCamera;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightStreamSource;

import org.json.JSONObject;

import java.io.File;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;
import java.util.Locale;
import java.util.Queue;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;

/**
 * Basic Limelight AprilTag check: move the robot (or the tags) by hand and watch what the Limelight sees.
 * No turret, odometry or Hive logic, only the Limelight.
 *
 * VIDEO: the Limelight's stream with a green box and the id drawn on every tag it detects.
 *   Driver Station: menu -> "Camera Stream" (tap the image to refresh). FTC Dashboard: Camera card (live).
 *   Boxes the wrong size / offset: set LIMELIGHT_IMAGE_WIDTH_PX (Dashboard Config) to the pipeline's resolution width.
 * TELEMETRY: Limelight config (device, connection, pipeline index/type, fps, cpu, ram, temp; /status polled
 * once a second on its own thread), then per tag id, tx/ty, area, pixel center, and the tag's distance and position from the camera.
 * Tag table: one fixed row per tag id ever seen, so rows don't come and go as tags flicker; GP1 Y clears it.
 * EXPOSURE CALIBRATION: runs from INIT on, run after run until done (GP1 A stops / restarts): AprilTagCalibrationAction (dpad left/right picks RED/BLUE tags): it
 * starts at the last saved exposure and tries +10, -10, +20, -20 ... around it until all four of our tags are steady, sets it and saves it to a new file on the Control Hub, which
 * every AprilTagDetectionAction loads (newest file) at start. Start also saves it on the Limelight pipeline.
 * Pipeline 0 only: it is the one pipeline the robot uses (both alliances) and is saved with NO tag ID filter, so
 * every tag in view gets a label. Our code picks its alliance's tags itself (HiveStateDetectionAction).
 * CAMERA TUNING (for bright sun vs dim rooms): dpad up/down exposure, RB/LB sensor gain, RT/LT black level. Changes
 * are live on the Limelight but NOT saved: Start saves them to the current pipeline, X goes back to the saved values,
 * and stopping the OpMode drops anything unsaved. Telemetry "bright" / "clipped" = how washed out the image is.
 * Logcat tag Vision_AprilTagTest: one line per change in the seen tag ids.
 */
@Config
@TeleOp(name = "AprilTagDetectionCalibrationTest", group = "Check")
public class AprilTagDetectionCalibrationTest extends KOpMode {
    public static final String TAG = "Vision_AprilTagTest";
    /** Width (px) of the image the Limelight's corner points are in = its pipeline resolution. */
    public static double LIMELIGHT_IMAGE_WIDTH_PX = 1280;
    static final long STATUS_POLL_MS = 1000;
    static final int LABEL_PURPLE = Color.rgb(75, 0, 130); // dark purple (indigo) for the tag id
    /** A tag missing for less than this keeps showing its last numbers (stops one-frame dropouts flickering the row). */
    public static long HOLD_MS = 300;

    /** The Limelight video with a box on every tag of the newest result. */
    static final class TagBoxStream implements CameraStreamSource {
        final LimelightStreamSource video = new LimelightStreamSource();
        volatile LLResult result = null;

        @Override
        public void getFrameBitmap(Continuation<? extends Consumer<Bitmap>> continuation) {
            Bitmap frame = video.getLatestFrame();
            // Never hand out null: FTC Dashboard's stream thread crashes on a null frame and never restarts.
            if (frame != null) measureBrightness(frame);
            Bitmap drawn = frame == null ? waitingImage() : drawBoxes(frame, result);
            continuation.dispatch(consumer -> consumer.accept(drawn));
        }

        volatile double brightnessPct = Double.NaN; // average image brightness, 0-100
        volatile double clippedPct = Double.NaN;    // share of pixels that are pure white (overexposed)

        /** Average brightness and the share of blown-out pixels, from a 40 x 30 grid of samples. */
        private void measureBrightness(Bitmap frame) {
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
            brightnessPct = sum * 100.0 / (255.0 * n);
            clippedPct = clipped * 100.0 / n;
        }

        private Bitmap waiting = null;

        /** Black placeholder shown until the first Limelight frame arrives. */
        private Bitmap waitingImage() {
            if (waiting == null) {
                waiting = Bitmap.createBitmap(320, 240, Bitmap.Config.ARGB_8888);
                Canvas canvas = new Canvas(waiting);
                canvas.drawColor(Color.BLACK);
                Paint text = new Paint();
                text.setColor(Color.WHITE);
                text.setTextSize(18);
                text.setAntiAlias(true);
                canvas.drawText("waiting for Limelight video...", 30, 125, text);
            }
            return waiting;
        }
    }

    static Bitmap drawBoxes(Bitmap frame, LLResult result) {
        Bitmap out = frame.copy(Bitmap.Config.ARGB_8888, true);
        if (result == null) return out;
        Canvas canvas = new Canvas(out);
        double scale = out.getWidth() / LIMELIGHT_IMAGE_WIDTH_PX;
        Paint box = new Paint();
        box.setColor(Color.GREEN);
        box.setStyle(Paint.Style.STROKE);
        box.setStrokeWidth(Math.max(2, out.getWidth() / 160f));
        box.setAntiAlias(true);
        // Id label: dark purple text on a white tag with a purple border, readable on bright and dark backgrounds.
        Paint text = new Paint();
        text.setColor(LABEL_PURPLE);
        text.setTextSize(Math.max(11, out.getWidth() / 32f));
        text.setFakeBoldText(true);
        text.setAntiAlias(true);
        text.setTextAlign(Paint.Align.CENTER);
        Paint labelFill = new Paint();
        labelFill.setColor(Color.WHITE);
        labelFill.setStyle(Paint.Style.FILL);
        Paint labelEdge = new Paint();
        labelEdge.setColor(LABEL_PURPLE);
        labelEdge.setStyle(Paint.Style.STROKE);
        labelEdge.setStrokeWidth(2);

        // Pass 1: outline every tag and remember where it is (center, top, bottom).
        List<float[]> spots = new ArrayList<>(); // {id, centerX, centerY, topY, bottomY}
        for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
            float cx, cy, topY, bottomY;
            List<List<Double>> corners = f.getTargetCorners();
            if (corners != null && corners.size() >= 4) {
                Path path = new Path();
                float sumX = 0, sumY = 0;
                topY = Float.MAX_VALUE;
                bottomY = -Float.MAX_VALUE;
                for (int i = 0; i < corners.size(); i++) {
                    float x = (float) (corners.get(i).get(0) * scale);
                    float y = (float) (corners.get(i).get(1) * scale);
                    if (i == 0) path.moveTo(x, y); else path.lineTo(x, y);
                    sumX += x;
                    sumY += y;
                    topY = Math.min(topY, y);
                    bottomY = Math.max(bottomY, y);
                }
                path.close();
                canvas.drawPath(path, box);
                cx = sumX / corners.size();
                cy = sumY / corners.size();
            } else {
                // No corners sent ("Send corners" off in the pipeline): a square from the center and area.
                cx = (float) (f.getTargetXPixels() * scale);
                cy = (float) (f.getTargetYPixels() * scale);
                float half = (float) (Math.sqrt(f.getTargetArea() / 100.0 * out.getWidth() * out.getHeight()) / 2);
                canvas.drawRect(cx - half, cy - half, cx + half, cy + half, box);
                topY = cy - half;
                bottomY = cy + half;
            }
            spots.add(new float[]{f.getFiducialId(), cx, cy, topY, bottomY});
        }

        // Pass 2: one label per tag, OUTSIDE its box (the Limelight's 3D cube sticks up about one tag height, so
        // the label sits above that), never on top of another label, with a line back to the tag's center.
        spots.sort((p, q) -> Float.compare(p[1], q[1]));
        List<RectF> placed = new ArrayList<>();
        float pad = 3;
        float h = text.getTextSize() + 2 * pad;
        for (float[] spot : spots) {
            String id = String.valueOf((int) spot[0]);
            float w = text.measureText(id) + 2 * pad;
            float cx = spot[1], cy = spot[2], tagH = Math.max(4, spot[4] - spot[3]);
            float left = Math.max(0, Math.min(out.getWidth() - w, cx - w / 2));
            // Candidates, best first: above the cube, then higher and higher, then below the tag.
            List<RectF> candidates = new ArrayList<>();
            for (int k = 0; k < 6; k++) {
                float top = spot[3] - tagH - 4 - h - k * (h + 2);
                candidates.add(new RectF(left, top, left + w, top + h));
            }
            for (int k = 0; k < 3; k++) {
                float top = spot[4] + 4 + k * (h + 2);
                candidates.add(new RectF(left, top, left + w, top + h));
            }
            RectF label = null;
            for (RectF c : candidates) {
                if (c.top < 0 || c.bottom > out.getHeight()) continue;
                boolean overlaps = false;
                for (RectF other : placed) overlaps |= RectF.intersects(c, other);
                if (!overlaps) { label = c; break; }
            }
            if (label == null) { // no free spot: keep it on screen anyway
                float top = Math.max(0, Math.min(out.getHeight() - h, spot[3] - tagH - 4 - h));
                label = new RectF(left, top, left + w, top + h);
            }
            placed.add(label);
            float lineY = label.bottom < cy ? label.bottom : label.top;
            canvas.drawLine(label.centerX(), lineY, cx, cy, labelEdge);
            canvas.drawRect(label, labelFill);
            canvas.drawRect(label, labelEdge);
            canvas.drawText(id, label.centerX(), label.top + pad + text.getTextSize() * 0.85f, text);
        }
        return out;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        android.util.Log.i(TAG, "event=opModeStart version=calibration-loop-2"); // which build is running
        initializeRobot();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE); // columns line up on the Driver Station
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        final int pipeline = 0; // the only pipeline (both alliances, no ID filter)
        limelight.pipelineSwitch(pipeline);
        limelight.start();

        TagBoxStream stream = new TagBoxStream();
        CameraStreamServer.getInstance().setSource(stream);      // Driver Station "Camera Stream"
        FtcDashboard.getInstance().startCameraStream(stream, 20); // Dashboard Camera card (20 fps cap: 0 = no cap spins a core)

        // Every Limelight HTTP call (status, camera tuning) runs on this one thread, so a slow answer
        // can't stall the loop. The loop only queues commands (settings.commands) and reads the results.
        AtomicReference<LLStatus> status = new AtomicReference<>(null);
        AtomicInteger wantedPipeline = new AtomicInteger(pipeline);
        PipelineSettings settings = new PipelineSettings();
        Thread statusPoller = new Thread(() -> {
            long lastStatusMs = 0;
            while (!Thread.currentThread().isInterrupted()) {
                long now = System.currentTimeMillis();
                if (now - lastStatusMs >= STATUS_POLL_MS) {
                    lastStatusMs = now;
                    status.set(limelight.getStatus());
                }
                settings.service(limelight, wantedPipeline.get(), status.get());
                try {
                    Thread.sleep(50);
                } catch (InterruptedException e) {
                    return;
                }
            }
        }, "LimelightStatus");
        statusPoller.setDaemon(true);
        statusPoller.start();
        KLog.d(TAG, () -> "event=init device=" + limelight.getDeviceName() + " connection=" + limelight.getConnectionInfo()
                + " version=" + limelight.getVersion());

        AprilTagCalibrationAction calibration = null;
        // Calibrate from INIT on, run after run, until a run sees all four of our tags without flicker; then stop.
        // A stops it, or starts it again (e.g. after moving the robot or when the light changes).
        boolean autoCalibrate = true;
        int calibrationRuns = 0;
        long lastAliveLogMs = 0;
        String calibrationResult = "-";
        long lastFileCheckMs = 0;
        String fileExposure = "", fileName = "";
        String lastIds = "";
        Map<Integer, LLResultTypes.FiducialResult> lastSeen = new TreeMap<>(); // every tag id seen, sorted
        Map<Integer, Long> lastSeenMs = new HashMap<>();
        HiveStateDetectionAction.Cell pickedCell = HiveStateDetectionAction.Cell.A; // default: RED Cell A
        allianceColor = AllianceColor.RED;
        while (opModeInInit() || opModeIsActive()) {
            // Alliance: which tags the exposure calibration looks for.
            if (kGamePad1.isDpadLeftFirstPressed()) allianceColor = AllianceColor.RED;
            if (kGamePad1.isDpadRightFirstPressed()) allianceColor = AllianceColor.BLUE;
            // Cell pick on GP2, same buttons as HiveDetectionTest (GP1's face buttons are taken here):
            //   Y = RED Cell A    B = RED Cell B    X = BLUE Cell A    A = BLUE Cell B
            if (kGamePad2.isButtonYFirstPressed()) { allianceColor = AllianceColor.RED;  pickedCell = HiveStateDetectionAction.Cell.A; }
            if (kGamePad2.isButtonBFirstPressed()) { allianceColor = AllianceColor.RED;  pickedCell = HiveStateDetectionAction.Cell.B; }
            if (kGamePad2.isButtonXFirstPressed()) { allianceColor = AllianceColor.BLUE; pickedCell = HiveStateDetectionAction.Cell.A; }
            if (kGamePad2.isButtonAFirstPressed()) { allianceColor = AllianceColor.BLUE; pickedCell = HiveStateDetectionAction.Cell.B; }
            // The Cell's target tag (the one the Hive up check uses): red A 34, red B 33, blue A 42, blue B 41.
            // The calibration's goal: this tag is seen.
            int targetTagId = HiveStateDetectionAction.upCheckTagId(pickedCell, allianceColor);
            // Constant exposure tuning: AprilTagCalibrationAction runs again as soon as the last run ends
            // until one sees all four tags steady (that run saves a file on the hub). A stops / restarts it.
            if (kGamePad1.isButtonAFirstPressed()) {
                autoCalibrate = !autoCalibrate;
                if (calibration != null) calibration.cancel(); // stop now; the Limelight keeps the exposure it has
                calibration = null;                             // a restart begins a fresh series of runs
                if (autoCalibrate) {
                    calibrationRuns = 0;
                    calibrationResult = "-";
                }
            }
            boolean calibrating = calibration != null && !calibration.getIsDone();
            if (calibration != null && calibration.getIsDone() && autoCalibrate) { // a run just ended
                if (!calibration.hasFailed()) {
                    autoCalibrate = false; // all four steady: done
                    calibrationResult = String.format(Locale.US, "OK run %d: exp %.0f gain %.0f", calibrationRuns, calibration.getBestExposure(), calibration.getBestGain());
                } else {
                    calibrationResult = "run " + calibrationRuns + " " + calibration.getStatus();
                }
            }
            if (autoCalibrate && !calibrating) {
                calibrationRuns++;
                calibration = new AprilTagCalibrationAction(limelight, allianceColor, pickedCell); // targets the Cell's outermost tag
                calibration.setName("exposureCal");
                calibrating = true;
            }
            if (calibrating) {
                calibration.updateCheckDone();
                if (calibration.getIsDone() && !calibration.hasFailed()) {
                    settings.exposure = calibration.getBestExposure(); // what the Limelight now runs (unsaved)
                    settings.gain = calibration.getBestGain();
                    settings.tuneInfo = "CALIBRATED, Start saves";
                }
            }

            // Camera tuning: queued for the HTTP thread. Changes are live but NOT saved until Start.
            // Exposure buttons are ignored while the calibration is changing it.
            if (!calibrating && kGamePad1.isDpadUpFirstPressed()) settings.commands.add("exposure+");
            if (!calibrating && kGamePad1.isDpadDownFirstPressed()) settings.commands.add("exposure-");
            if (kGamePad1.isRightBumperFirstPressed()) settings.commands.add("gain+");
            if (kGamePad1.isLeftBumperFirstPressed()) settings.commands.add("gain-");
            if (kGamePad1.isRightTriggerFirstPressed()) settings.commands.add("black+");
            if (kGamePad1.isLeftTriggerFirstPressed()) settings.commands.add("black-");
            if (kGamePad1.isStartButtonFirstPressed()) settings.commands.add("save");
            if (!calibrating && kGamePad1.isButtonXFirstPressed()) settings.commands.add("undo");

            LLResult r = limelight.getLatestResult();
            stream.result = r;
            if (System.currentTimeMillis() - lastAliveLogMs >= 1000) { // always on (not KLog): is the loop running?
                lastAliveLogMs = System.currentTimeMillis();
                android.util.Log.i(TAG, String.format(Locale.US,
                        "event=alive auto=%b calibrating=%b run=%d status=%s trying=%.1f result=%s",
                        autoCalibrate, calibrating, calibrationRuns, calibration == null ? "-" : calibration.getStatus(),
                        calibration == null ? Double.NaN : calibration.getCurrentExposure(), calibrationResult));
            }

            if (kGamePad1.isButtonYFirstPressed()) { lastSeen.clear(); lastSeenMs.clear(); }

            List<LLResultTypes.FiducialResult> tags = r == null ? new ArrayList<>() : r.getFiducialResults();
            long nowMs = System.currentTimeMillis();
            StringBuilder ids = new StringBuilder();
            for (LLResultTypes.FiducialResult f : tags) {
                lastSeen.put(f.getFiducialId(), f);
                lastSeenMs.put(f.getFiducialId(), nowMs);
            }
            int seenNow = 0;
            for (Map.Entry<Integer, Long> e : lastSeenMs.entrySet()) {
                if (nowMs - e.getValue() <= HOLD_MS) { seenNow++; ids.append(e.getKey()).append(' '); }
            }

            // One fixed row per tag ever seen (Y clears), sorted by id: the layout only grows when a NEW id shows up.
            // A tag missing for under HOLD_MS keeps its last numbers, so a one-frame dropout doesn't blank the row.
            // Every line fits the Driver Station's ~28 monospace characters, so nothing wraps.
            // Calibration result first, so it is seen without scrolling.
            if (calibration != null && calibration.getIsDone()) {
                telemetry.addLine(calibration.hasFailed()
                        ? "!!! CALIBRATION FAILED !!!"
                        : String.format(Locale.US, "*** CALIBRATION DONE: %.1f ***", calibration.getBestExposure()));
                telemetry.addLine(calibration.getStatus());
            } else if (calibrating) {
                telemetry.addLine(String.format(Locale.US, "calibrating... exp %.1f", calibration.getCurrentExposure()));
            }
            telemetry.addLine("=== RAW CAMERA READING ===");
            telemetry.addLine(String.format(Locale.US, "tags: %2d now / %2d seen", seenNow, lastSeen.size()));
            telemetry.addLine("ID  DIST    TX    TY  AREA");
            telemetry.addLine("      mm   deg   deg     %");
            if (lastSeen.isEmpty()) telemetry.addLine("(no tags seen yet)");
            for (Map.Entry<Integer, LLResultTypes.FiducialResult> e : lastSeen.entrySet()) {
                long ago = nowMs - lastSeenMs.get(e.getKey());
                if (ago > HOLD_MS) {
                    telemetry.addLine(String.format(Locale.US, "%2d  lost %4.1fs", e.getKey(), Math.min(ago / 1000.0, 99.9)));
                    continue;
                }
                LLResultTypes.FiducialResult f = e.getValue();
                double[] mm = camMm(f);
                telemetry.addLine(String.format(Locale.US, "%2d %5.0f %+5.1f %+5.1f %5.3f",
                        e.getKey(), Math.min(Math.sqrt(mm[0] * mm[0] + mm[1] * mm[1] + mm[2] * mm[2]), 99999),
                        f.getTargetXDegrees(), f.getTargetYDegrees(), f.getTargetArea()));
            }
            telemetry.addLine("");
            telemetry.addLine("=== TAG FROM CAMERA ===");
            telemetry.addLine("x right, y down, z out");
            telemetry.addLine("ID     X     Y     Z   YAW");
            telemetry.addLine("      mm    mm    mm   deg");
            if (lastSeen.isEmpty()) telemetry.addLine("(no tags seen yet)");
            for (Map.Entry<Integer, LLResultTypes.FiducialResult> e : lastSeen.entrySet()) {
                if (nowMs - lastSeenMs.get(e.getKey()) > HOLD_MS) {
                    telemetry.addLine(String.format(Locale.US, "%2d  lost", e.getKey()));
                    continue;
                }
                double[] mm = camMm(e.getValue());
                telemetry.addLine(String.format(Locale.US, "%2d %+5.0f %+5.0f %5.0f %+5.1f",
                        e.getKey(), mm[0], mm[1], mm[2], e.getValue().getTargetPoseCameraSpace().getOrientation().getYaw()));
            }
            telemetry.addLine("");
            telemetry.addLine("=== EXPOSURE CALIBRATION ===");
            row("alliance", allianceColor + "  dpad < >");
            row("cell", allianceColor + " " + pickedCell + "  GP2 Y/B/X/A");
            row("target", "tag " + targetTagId + (tagInFrame(r, targetTagId) ? "  SEEN" : "  not seen"));
            row("auto", autoCalibrate ? String.format(Locale.US, "run %d (A stops)", calibrationRuns) : "OFF (A starts)");
            row("result", calibrationResult);
            row("status", calibration == null ? "-" : calibration.getStatus());
            row("trying", calibrating ? String.format(Locale.US, "%.1f", calibration.getCurrentExposure()) : "-");
            if (nowMs - lastFileCheckMs > 1000) { // a directory listing: once a second is plenty
                lastFileCheckMs = nowMs;
                File latest = LimelightAprilTagCamera.latestExposureFile();
                fileExposure = latest == null ? "none (camera default)"
                        : String.format(Locale.US, "%.1f", LimelightAprilTagCamera.readExposureFile(latest));
                fileName = latest == null ? "-" : latest.getName().replace("exposure_", "").replace(".txt", "");
            }
            row("file", fileExposure);
            row("saved", fileName);
            if (calibration != null && !calibration.getResultLines().isEmpty()) {
                telemetry.addLine("  exp  gain stage  tags/f clip");
                for (String line : calibration.getResultLines()) telemetry.addLine(line);
            }
            telemetry.addLine("");
            telemetry.addLine(String.format(Locale.US, "=== CAMERA TUNING pipe %d ===", pipeline));
            telemetry.addLine(String.format(Locale.US, "bright  %3.0f %%  clipped %3.0f %%", stream.brightnessPct, stream.clippedPct));
            // While calibrating, the exposure the Limelight is running right now is the one being tried.
            row("exposure", settings.show(calibrating ? calibration.getCurrentExposure() : settings.exposure)
                    + (calibrating ? "  (cal)" : "  dpad ^v"));
            row("gain", settings.show(settings.gain) + "  RB/LB");
            row("black", settings.show(settings.black) + "  RT/LT");
            row("state", settings.tuneInfo);
            telemetry.addLine("");
            addConfigTelemetry(limelight, status.get(), r, pipeline, settings.filterInfo);
            telemetry.addLine("");
            telemetry.addLine("=== CONTROLS ===");
            telemetry.addLine("A         auto exposure on/off");
            telemetry.addLine("dpad < >  alliance RED/BLUE");
            telemetry.addLine("dpad ^ v  exposure +/-");
            telemetry.addLine("RB / LB   gain +/-");
            telemetry.addLine("RT / LT   black level +/-");
            telemetry.addLine("Start     SAVE to Limelight");
            telemetry.addLine("X         undo (back to saved)");
            telemetry.addLine("Y         clear tag table");
            telemetry.addLine("video: menu > Camera Stream");
            telemetry.update();
            if (r == null) continue;

            String idsNow = ids.toString().trim();
            if (!idsNow.equals(lastIds)) {
                lastIds = idsNow;
                KLog.d(TAG, () -> "event=tags pipe=" + r.getPipelineIndex() + " ids=[" + idsNow + "]");
            }
        }

        if (calibration != null) calibration.cancel();
        statusPoller.interrupt();
        // Nothing unsaved survives the test: reloading puts the pipeline back exactly as stored on the Limelight
        // (unsaved tuning dropped). Settings saved with Start are what is stored.
        boolean reloaded = limelight.reloadPipeline();
        KLog.d(TAG, () -> "event=pipelineRestored reloadOk=" + reloaded);
        CameraStreamServer.getInstance().setSource(null);
        FtcDashboard.getInstance().stopCameraStream();
        stream.video.close();
        limelight.stop();
        cleanupRobot();
    }

    /**
     * The running pipeline's camera settings (exposure, sensor gain, black level), changed live through
     * the Limelight REST API. Plain update-pipeline changes are NOT saved, so they last only until the pipeline is
     * reloaded (runOpMode reloads it at stop); "save" adds ?flush=1 to store them. Setting names are found in the
     * stored pipeline by name, not guessed, and logged once (event=pipelineKeys) so they can be checked.
     * Everything except the volatile fields and the command queue runs on the status thread only.
     */
    static final class PipelineSettings {
        final Queue<String> commands = new ConcurrentLinkedQueue<>();
        volatile String filterInfo = "loading...";
        volatile String tuneInfo = "loading...";
        volatile double exposure = Double.NaN, gain = Double.NaN, black = Double.NaN;

        private int loadedFor = -1;                       // pipeline the values below belong to
        private String exposureKey, gainKey, blackKey;    // null = this pipeline has no such setting
        private boolean exposureInt, gainInt, blackInt;   // stored as whole numbers: send them back that way
        private boolean unsaved = false;

        String show(double v) {
            return Double.isNaN(v) ? "     --" : String.format(Locale.US, "%7.1f", v);
        }

        /** One step of the status thread: (re)load after a pipeline switch, then run the queued commands. */
        void service(Limelight3A limelight, int wantedPipeline, LLStatus st) {
            try {
                // update-pipeline changes the CURRENT pipeline: wait until the Limelight really runs the wanted one.
                if (loadedFor != wantedPipeline) {
                    commands.clear(); // presses for the old pipeline
                    if (st == null || st.getPipelineIndex() != wantedPipeline) return;
                    load(wantedPipeline);
                    loadedFor = wantedPipeline;
                }
                String cmd;
                while ((cmd = commands.poll()) != null) {
                    switch (cmd) {
                        case "exposure+": case "exposure-":
                            exposure = step(exposureKey, exposure, exposureInt, cmd.endsWith("+"));
                            break;
                        case "gain+": case "gain-":
                            gain = step(gainKey, gain, gainInt, cmd.endsWith("+"));
                            break;
                        case "black+": case "black-":
                            black = step(blackKey, black, blackInt, cmd.endsWith("+"));
                            break;
                        case "save":
                            save();
                            break;
                        case "undo":
                            limelight.reloadPipeline(); // back to what is stored
                            load(loadedFor);
                            KLog.d(TAG, "event=tuneUndo");
                            break;
                    }
                }
            } catch (Exception e) {
                tuneInfo = "error, see log";
                KLog.d(TAG, () -> "event=pipelineError " + e);
                loadedFor = -1; // try again next time
            }
        }

        /** Read the stored pipeline: find the camera settings and show its tag ID filter (should be none). */
        private void load(int index) throws Exception {
            JSONObject stored = new JSONObject(http("GET", "/pipeline-atindex?index=" + index, null));
            exposureKey = gainKey = blackKey = null;
            StringBuilder filters = new StringBuilder();
            for (Iterator<String> it = stored.keys(); it.hasNext(); ) {
                String key = it.next();
                String k = key.toLowerCase(Locale.US);
                if (k.contains("idfilter") || k.contains("id_filter")) {
                    filters.append(stored.get(key)); // "" = no filter
                } else if (k.equals("exposure") || (exposureKey == null && k.contains("exposure"))) {
                    exposureKey = key;
                } else if (k.equals("sensor_gain") || (gainKey == null && k.contains("gain"))) {
                    gainKey = key;
                } else if (k.equals("black_level_offset") || (blackKey == null && k.contains("black"))) {
                    blackKey = key;
                }
            }
            filterInfo = filters.length() == 0 ? "none (all tags)" : "ON " + filters;
            exposure = read(stored, exposureKey);
            gain = read(stored, gainKey);
            black = read(stored, blackKey);
            exposureInt = isInt(stored, exposureKey);
            gainInt = isInt(stored, gainKey);
            blackInt = isInt(stored, blackKey);
            unsaved = false;
            tuneInfo = "saved values";
            String ek = exposureKey, gk = gainKey, bk = blackKey, fi = filterInfo;
            KLog.d(TAG, () -> "event=pipelineKeys pipe=" + index + " exposure=" + ek + " gain=" + gk + " black=" + bk
                    + " idFilter=" + fi + " all=" + stored.names());
        }

        /** Move one setting a step (about 25 %, at least 1) up or down and send it, unsaved. */
        private double step(String key, double value, boolean whole, boolean up) throws Exception {
            if (key == null || Double.isNaN(value)) {
                tuneInfo = "not in this pipeline";
                return value;
            }
            double d = Math.max(1, Math.abs(value) * 0.25);
            double next = Math.max(0, up ? value + d : value - d);
            if (whole) next = Math.round(next);
            JSONObject update = new JSONObject();
            if (whole) update.put(key, (long) next); else update.put(key, next);
            http("POST", "/update-pipeline", update.toString());
            unsaved = true;
            tuneInfo = "UNSAVED (Start)";
            double sent = next;
            KLog.d(TAG, () -> "event=tune " + key + "=" + sent);
            return next;
        }

        /** Store the tuned values on the Limelight (saving stores the whole running pipeline). */
        private void save() throws Exception {
            JSONObject update = new JSONObject();
            if (exposureKey != null) put(update, exposureKey, exposure, exposureInt);
            if (gainKey != null) put(update, gainKey, gain, gainInt);
            if (blackKey != null) put(update, blackKey, black, blackInt);
            http("POST", "/update-pipeline?flush=1", update.toString());
            unsaved = false;
            tuneInfo = "SAVED pipe " + loadedFor;
            KLog.d(TAG, () -> "event=tuneSaved pipe=" + loadedFor + " " + update);
        }

        private static void put(JSONObject o, String key, double v, boolean whole) throws Exception {
            if (whole) o.put(key, Math.round(v)); else o.put(key, v);
        }

        private static double read(JSONObject o, String key) {
            return key == null ? Double.NaN : o.optDouble(key, Double.NaN);
        }

        private static boolean isInt(JSONObject o, String key) {
            Object v = key == null ? null : o.opt(key);
            return v instanceof Integer || v instanceof Long;
        }
    }

    private static String http(String method, String path, String body) throws Exception {
        return LimelightAprilTagCamera.http(method, path, body);
    }

    /** Tag position from the camera in mm: x right, y down, z out of the lens. */
    /** Is this tag id in this Limelight result? */
    private static boolean tagInFrame(LLResult r, int tagId) {
        if (r == null || !r.isValid()) return false;
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) if (f.getFiducialId() == tagId) return true;
        return false;
    }

    private static double[] camMm(LLResultTypes.FiducialResult f) {
        Pose3D p = f.getTargetPoseCameraSpace();
        return new double[]{p.getPosition().x * 1000, p.getPosition().y * 1000, p.getPosition().z * 1000};
    }

    /** Limelight connection, device status (from /status) and the running pipeline's settings. */
    private void addConfigTelemetry(Limelight3A limelight, LLStatus s, LLResult r, int askedPipeline, String filterInfo) {
        telemetry.addLine("=== LIMELIGHT CONFIG ===");
        row("IDfilter", filterInfo.length() > 19 ? filterInfo.substring(0, 19) : filterInfo);
        row("device", limelight.getDeviceName() + " v" + limelight.getVersion());
        row("link", (limelight.isConnected() ? "connected" : "NOT CONNECTED") + (limelight.isRunning() ? "" : " STOPPED"));
        row("updated", String.format(Locale.US, "%5d ms ago", limelight.getTimeSinceLastUpdate()));
        if (r == null) {
            row("result", "NONE");
        } else {
            row("pipe", String.format(Locale.US, "%d (asked %d)", r.getPipelineIndex(), askedPipeline));
            row("type", r.getPipelineType());
            row("capture", String.format(Locale.US, "%5.1f ms", r.getCaptureLatency()));
            row("process", String.format(Locale.US, "%5.1f ms", r.getTargetingLatency()));
            row("parse", String.format(Locale.US, "%5.1f ms", r.getParseLatency()));
            row("stale", String.format(Locale.US, "%5d ms", r.getStaleness()));
        }
        if (s == null) {
            row("status", "waiting...");
        } else {
            row("name", s.getName());
            row("hw/cam", String.format(Locale.US, "%d / %d", s.getHwType(), s.getCid()));
            row("images", String.format(Locale.US, "%d", s.getPipeImgCount()));
            row("fps", String.format(Locale.US, "%5.0f", s.getFps()));
            row("cpu", String.format(Locale.US, "%5.0f %%", s.getCpu()));
            row("ram", String.format(Locale.US, "%5.0f %%", s.getRam()));
            row("temp", String.format(Locale.US, "%5.0f C", s.getTemp()));
            row("snapshot", String.format(Locale.US, "%d", s.getSnapshotMode()));
            row("yaw", String.format(Locale.US, "%+5.1f deg", s.getFinalYaw()));
        }
        row("overlayW", String.format(Locale.US, "%.0f px", LIMELIGHT_IMAGE_WIDTH_PX));
    }

    /** One "label  value" config line with the labels in a fixed-width column. */
    private void row(String label, String value) {
        telemetry.addLine(String.format(Locale.US, "%-8s %s", label, value));
    }
}
