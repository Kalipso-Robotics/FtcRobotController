package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AprilTagCamera;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightAprilTagCamera;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagObservation;

import java.util.Collections;
import java.util.List;

/**
 * AprilTag DETECTION only: runs the camera and keeps the tags of the newest frame. Nothing about the Hive, the robot
 * position or odometry lives here: HiveStateDetectionAction reads these tags and works that out.
 * Runs on its own thread (OpModeUtilities.runAprilTagExecutorService), every 10 ms.
 *
 * The camera sits behind AprilTagCamera, so the Arducam (KAprilTagProcessor) can replace the Limelight:
 *   new AprilTagDetectionAction(opModeUtilities, alliance, kAprilTagProcessor);
 * At start it applies the newest exposure AprilTagCalibrationAction saved (none = the camera's own default).
 * setEnabled(false) turns the camera off between viewpoints.
 */
public class AprilTagDetectionAction extends Action {
    public static final String TAG = "Vision_Limelight";

    private final OpModeUtilities opModeUtilities;
    private final AprilTagCamera camera;

    private boolean enabled = true; // the constructor starts the camera
    private long lastCameraFrameId = -1;

    // The newest frame, for readers on any thread (HiveStateDetectionAction).
    private volatile List<TagObservation> latestTags = Collections.emptyList();
    private volatile long frameCount = 0;          // +1 for every new frame handled
    private volatile boolean cameraNumbersFrames = false; // false = the camera cannot tell one frame from the next
    private volatile long cameraOnCount = 0;       // +1 every time the camera is (re)started

    public AprilTagDetectionAction(OpModeUtilities opModeUtilities, AllianceColor allianceColor) {
        this(opModeUtilities, new LimelightAprilTagCamera(opModeUtilities, allianceColor));
    }

    public AprilTagDetectionAction(OpModeUtilities opModeUtilities, AprilTagCamera camera) {
        this.opModeUtilities = opModeUtilities;
        this.camera = camera;
        this.camera.start();
        // Newest exposure from AprilTagCalibrationAction's files; none = the camera's default.
        if (camera instanceof LimelightAprilTagCamera) ((LimelightAprilTagCamera) camera).applySavedExposure();
    }

    public AprilTagCamera getCamera() {
        return camera;
    }

    public OpModeUtilities getOpModeUtilities() {
        return opModeUtilities;
    }

    /** Tags in the newest frame (empty if none). */
    public List<TagObservation> getLatestTags() {
        return latestTags;
    }

    /** Goes up by one for every new frame: a reader that saw the same count already has this frame. */
    public long getFrameCount() {
        return frameCount;
    }

    /** True if the camera numbers its frames, so a frame without tags really means "no tags" (not "no frame"). */
    public boolean cameraNumbersFrames() {
        return cameraNumbersFrames;
    }

    /** Goes up by one every time the camera is turned (back) on. */
    public long getCameraOnCount() {
        return cameraOnCount;
    }

    /**
     * Turn the camera on or off (autos switch it off between viewpoints to save the Limelight and the CPU).
     * Only talks to the camera when the state really changes.
     * synchronized: called from the main loop while update() runs on the vision thread.
     */
    public synchronized void setEnabled(boolean enabled) {
        if (enabled == this.enabled) return;
        this.enabled = enabled;
        if (enabled) {
            lastCameraFrameId = -1;
            cameraOnCount++;
            camera.start();
        } else {
            camera.stop();
            latestTags = Collections.emptyList();
        }
        KLog.d(TAG, () -> "event=camera enabled=" + enabled);
    }

    public synchronized boolean isEnabled() {
        return enabled;
    }

    @Override
    protected synchronized void update() {
        // Action only logs "STARTED" until a subclass sets this; this runs every 10 ms, so without it the
        // STARTED spam evicts every other log from logcat.
        hasStarted = true;
        if (!enabled) return;

        // The thread polls every 10 ms but the Limelight is slower: skip a frame we already have.
        long cameraFrameId = camera.getLatestFrameId();
        cameraNumbersFrames = cameraFrameId != -1;
        if (cameraNumbersFrames && cameraFrameId == lastCameraFrameId) return;
        lastCameraFrameId = cameraFrameId;

        latestTags = camera.getLatestObservations();
        frameCount++;
    }
}
