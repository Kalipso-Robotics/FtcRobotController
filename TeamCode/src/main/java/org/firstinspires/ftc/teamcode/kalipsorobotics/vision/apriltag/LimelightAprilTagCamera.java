package org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * AprilTagCamera backed by the Limelight 3A. Owns the pipeline-per-alliance setup and
 * the Limelight-specific pose-frame conversion; everything downstream only ever sees
 * normalized TagObservations.
 */
public class LimelightAprilTagCamera implements AprilTagCamera {

    private final OpModeUtilities opModeUtilities;
    private final Limelight3A limelight;

    public LimelightAprilTagCamera(OpModeUtilities opModeUtilities, AllianceColor allianceColor) {
        this.opModeUtilities = opModeUtilities;
        limelight = opModeUtilities.getHardwareMap().get(Limelight3A.class, "limelight");
        switchPipeline(allianceColor == AllianceColor.RED ? 0 : 1);
    }

    public Limelight3A getLimelight() {
        return limelight;
    }

    @Override
    public void start() {
        limelight.start();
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
                    tagRelCamPose.getPosition().z * 1000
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
}
