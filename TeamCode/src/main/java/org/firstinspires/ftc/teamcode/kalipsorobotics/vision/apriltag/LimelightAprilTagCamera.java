package org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;

import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * AprilTagCamera backed by the Limelight 3A. Owns the pipeline setup (pipeline 0 for both alliances) and
 * the Limelight-specific pose-frame conversion; everything downstream only ever sees
 * normalized TagObservations.
 */
public class LimelightAprilTagCamera implements AprilTagCamera {

    /** The Limelight's REST API, as the Control Hub sees it (same address as LimelightStreamSource). */
    public static final String API_URL = "http://172.29.0.1:5807";
    /** The pipeline setting name for exposure (read from the Limelight's pipeline JSON, 2026-12-19). */
    public static final String EXPOSURE_KEY = "exposure";
    /** Where AprilTagCalibrationAction saves exposures on the Control Hub (one file per calibration). */
    public static final String EXPOSURE_DIR = "/sdcard/FIRST/limelight";

    private final OpModeUtilities opModeUtilities;
    private final Limelight3A limelight;

    public LimelightAprilTagCamera(OpModeUtilities opModeUtilities, AllianceColor allianceColor) {
        this.opModeUtilities = opModeUtilities;
        limelight = opModeUtilities.getHardwareMap().get(Limelight3A.class, "limelight");
        // One pipeline for both alliances, saved on the Limelight with NO tag ID filter: it reports every tag it sees
        // and HiveStateDetectionAction keeps only this alliance's tags (TagDetail.Status.NOT_OURS for the rest).
        switchPipeline(0);
    }

    public Limelight3A getLimelight() {
        return limelight;
    }

    @Override
    public void start() {
        limelight.start();
    }

    /**
     * Use the newest camera settings AprilTagCalibrationAction saved on the Control Hub (latestExposureFile): exposure,
     * and gain + black level when the file has them (older files only have exposure). With no file, keep the camera's
     * default (what is saved on the pipeline). HTTP, so on its own thread. Not saved on the Limelight. Called by
     * AprilTagDetectionAction when it starts.
     */
    public void applySavedExposure() {
        File file = latestExposureFile();
        if (file == null) {
            KLog.d("AprilTag", () -> "event=exposure source=cameraDefault (no saved file)");
            return;
        }
        Thread t = new Thread(() -> {
            try {
                applyCameraFile(file);
            } catch (Exception e) {
                KLog.d("AprilTag", () -> "event=exposureError " + e);
            }
        }, "LimelightExposure");
        t.setDaemon(true);
        t.start();
    }

    /** Set what this file holds (exposure, gain, black; a missing one is left alone). Blocking HTTP: not on the main loop. */
    public static void applyCameraFile(File file) throws Exception {
        double exposure = readExposureFile(file);
        double gain = readFileSetting(file, "gain");
        double black = readFileSetting(file, "black");
        setCameraSettings(exposure, gain, black);
        KLog.d("AprilTag", () -> "event=exposure source=file file=" + file.getName() + " exposure=" + exposure
                + " gain=" + gain + " black=" + black);
    }

    /** Write a NEW camera settings file (never overwrites, so older results stay); returns it. */
    public static File saveCameraFile(double exposure, double gain, double black, String note) throws IOException {
        File dir = new File(EXPOSURE_DIR);
        if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("cannot make " + dir);
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss_SSS", Locale.US).format(new Date());
        File file = new File(dir, "exposure_" + stamp + ".txt");
        try (FileWriter w = new FileWriter(file)) {
            w.write("exposure=" + exposure + "\n");
            w.write("gain=" + gain + "\n");
            w.write("black=" + black + "\n");
            w.write(note + "\n");
        }
        return file;
    }

    /** The newest exposure file (last written; name breaks ties), null if there is none. */
    public static File latestExposureFile() {
        File[] files = new File(EXPOSURE_DIR).listFiles((d, name) -> name.startsWith("exposure_") && name.endsWith(".txt"));
        File newest = null;
        if (files == null) return null;
        for (File f : files) {
            if (newest == null || f.lastModified() > newest.lastModified()
                    || (f.lastModified() == newest.lastModified() && f.getName().compareTo(newest.getName()) > 0)) {
                newest = f;
            }
        }
        return newest;
    }

    /** The "exposure=" value in a file, NaN if it can't be read. */
    public static double readExposureFile(File file) {
        return readFileSetting(file, "exposure");
    }

    /** The "<name>=" value in a file ("exposure", "gain", "black"), NaN if it is not there or can't be read. */
    public static double readFileSetting(File file, String name) {
        try (BufferedReader in = new BufferedReader(new FileReader(file))) {
            String line;
            while ((line = in.readLine()) != null) {
                if (line.startsWith(name + "=")) return Double.parseDouble(line.substring(name.length() + 1).trim());
            }
        } catch (Exception e) {
            KLog.d("AprilTag", () -> "event=exposureFileError file=" + file + " " + e);
        }
        return Double.NaN;
    }

    /** Set the running pipeline's exposure (Limelight units), not saved. Blocking HTTP call: not on the main loop. */
    public static void setExposure(double exposure) throws Exception {
        setCameraSettings(exposure, Double.NaN, Double.NaN);
    }

    // The pipeline's own names for gain and black level, read from the Limelight (findKeys): they are NOT the names
    // the docs suggest (2026-12-20 the gain was "lcgain", not "sensor_gain"; a wrong name is silently ignored).
    private static volatile String gainKey = null;
    private static volatile String blackKey = null;
    private static volatile boolean keysFound = false;

    /** The running pipeline's settings (index 0, the one the robot uses) as JSON. Blocking HTTP. */
    public static JSONObject readPipeline() throws Exception {
        return new JSONObject(http("GET", "/pipeline-atindex?index=0", null));
    }

    /** Find the gain and black level names once (an exact match first, else any name containing gain / black). */
    private static synchronized void findKeys() throws Exception {
        if (keysFound) return;
        JSONObject pipeline = readPipeline();
        String gain = null, black = null;
        for (java.util.Iterator<String> it = pipeline.keys(); it.hasNext(); ) {
            String key = it.next();
            String k = key.toLowerCase(Locale.US);
            if (k.equals("lcgain") || k.equals("sensor_gain") || (gain == null && k.contains("gain"))) gain = key;
            if (k.equals("black_level_offset") || (black == null && k.contains("black"))) black = key;
        }
        gainKey = gain;
        blackKey = black;
        keysFound = true;
        String g = gain, b = black;
        KLog.d("AprilTag", () -> "event=cameraKeys gain=" + g + " black=" + b + " all=" + pipeline.names());
        android.util.Log.i("Vision_ExposureCal", "event=cameraKeys gain=" + g + " black=" + b);
    }

    /** The pipeline's gain setting name, null if it has none. Blocking HTTP the first time. */
    public static String gainKey() throws Exception {
        findKeys();
        return gainKey;
    }

    /** The pipeline's black level setting name, null if it has none. Blocking HTTP the first time. */
    public static String blackKey() throws Exception {
        findKeys();
        return blackKey;
    }

    /**
     * Set exposure, gain and black level on the running pipeline in one call, not saved. NaN = leave that one
     * alone (also a setting the pipeline does not have). Whole numbers go as integers. Blocking HTTP: not on the
     * main loop.
     */
    public static void setCameraSettings(double exposure, double gain, double black) throws Exception {
        findKeys();
        StringBuilder json = new StringBuilder("{");
        appendSetting(json, EXPOSURE_KEY, exposure);
        appendSetting(json, gainKey, gain);
        appendSetting(json, blackKey, black);
        json.append('}');
        if (json.length() == 2) return; // nothing to set
        http("POST", "/update-pipeline", json.toString());
    }

    private static void appendSetting(StringBuilder json, String key, double value) {
        if (key == null || Double.isNaN(value)) return;
        if (json.length() > 1) json.append(',');
        json.append('"').append(key).append("\":");
        if (value == Math.rint(value)) json.append((long) value);
        else json.append(value);
    }

    @Override
    public void stop() {
        limelight.stop();
    }

    @Override
    public List<TagObservation> getLatestObservations() {
        return observationsFrom(limelight.getLatestResult());
    }

    private double lastLoggedTimestamp = Double.NaN;

    /**
     * Observations from ONE given Limelight result, so a caller can pair them with that same result's raw data.
     * Logs one compact line per NEW Limelight frame (the full JSON on every call flooded logcat and Android's
     * "chatty" filter then dropped the vision logs).
     */
    public List<TagObservation> observationsFrom(LLResult result) {
        if (result != null && result.getTimestamp() != lastLoggedTimestamp) {
            lastLoggedTimestamp = result.getTimestamp();
            KLog.d("AprilTag", () -> {
                StringBuilder ids = new StringBuilder();
                for (LLResultTypes.FiducialResult f : result.getFiducialResults()) ids.append(f.getFiducialId()).append(' ');
                return String.format(java.util.Locale.US, "event=llFrame ts=%.1f valid=%b pipe=%d captureMs=%.1f pipelineMs=%.1f staleMs=%d ids=[%s]",
                        result.getTimestamp(), result.isValid(), result.getPipelineIndex(), result.getCaptureLatency(),
                        result.getTargetingLatency(), result.getStaleness(), ids.toString().trim());
            });
        }

        if (result == null || !result.isValid()) {
            return Collections.emptyList();
        }
        // A result that sat around (camera just restarted, or a dropped connection) is from an old viewpoint.
        boolean stale = result.getStaleness() > AprilTagConfig.MAX_LIMELIGHT_STALENESS_MS;
        if (stale) {
            return Collections.emptyList();
        }

        List<TagObservation> observations = new ArrayList<>();
        for (LLResultTypes.FiducialResult fiducialResult : result.getFiducialResults()) {
            Pose3D tagRelCamPose = fiducialResult.getTargetPoseCameraSpace();
            Pose3D camRelTagPose = fiducialResult.getCameraPoseTargetSpace();

            double rawPitchDeg = camRelTagPose.getOrientation().getPitch();
            double rawCamPoseX = camRelTagPose.getPosition().x;
            double rawCamPoseZ = camRelTagPose.getPosition().z;

            double camRelTagTheta = MathFunctions.angleWrapRad(Math.toRadians(180 + rawPitchDeg));
            Position camRelTagPos = new Position(-rawCamPoseZ * 1000, -rawCamPoseX * 1000, camRelTagTheta);

            observations.add(new TagObservation(
                    fiducialResult.getFiducialId(),
                    camRelTagPos,
                    rawPitchDeg,
                    tagRelCamPose.getPosition().x * 1000,
                    tagRelCamPose.getPosition().y * 1000,
                    tagRelCamPose.getPosition().z * 1000,
                    new double[]{camRelTagPose.getPosition().x, camRelTagPose.getPosition().y, camRelTagPose.getPosition().z}
            ));
        }
        return observations;
    }

    /**
     * The Limelight's own capture time of the latest frame: the same number until the camera sends a NEW frame.
     * (getControlHubTimeStamp changes every time the SDK polls, even for the same frame.)
     */
    @Override
    public long getLatestFrameId() {
        LLResult result = limelight.getLatestResult();
        return result == null ? -1 : Double.doubleToLongBits(result.getTimestamp());
    }

    private void switchPipeline(int index) {
        boolean switched = limelight.pipelineSwitch(index);
        if (!switched) {
            opModeUtilities.getOpMode().sleep(150);
            limelight.pipelineSwitch(index);
        }
    }

    /** One request to the Limelight's REST API (port 5807 on the Control Hub's USB network); returns the body. */
    public static String http(String method, String path, String body) throws Exception {
        HttpURLConnection c = (HttpURLConnection) new URL(API_URL + path).openConnection();
        try {
            c.setRequestMethod(method);
            c.setConnectTimeout(1000);
            c.setReadTimeout(2000);
            if (body != null) {
                c.setDoOutput(true);
                c.setRequestProperty("Content-Type", "application/json");
                try (OutputStream out = c.getOutputStream()) {
                    out.write(body.getBytes(StandardCharsets.UTF_8));
                }
            }
            int code = c.getResponseCode();
            if (code / 100 != 2) throw new Exception(method + " " + path + " -> HTTP " + code);
            StringBuilder sb = new StringBuilder();
            try (BufferedReader in = new BufferedReader(new InputStreamReader(c.getInputStream(), StandardCharsets.UTF_8))) {
                String line;
                while ((line = in.readLine()) != null) sb.append(line);
            }
            return sb.toString();
        } finally {
            c.disconnect();
        }
    }
}
