package org.firstinspires.ftc.teamcode.kalipsorobotics.test.cameraVision;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.AprilTagDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.ShootSecondAuto;
import org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero.RezeroDecision;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero.ResetOdometryToLimelight;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.VisionPose;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightAprilTagCamera;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightStreamSource;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagObservation;

import java.util.List;
import java.util.Locale;

/**
 * Limelight check through the real code path (LimelightAprilTagCamera -> AprilTagDetectionAction -> SharedData):
 * AprilTag re-zero and Hive goal state (which Cell is up).
 * INIT: pick the start pose on GP1 (X keep auto pose / corner, dpad up near corner, right far corner,
 * left ThreeTipSoloAuto start, down ShootSecondAuto start). Odometry starts there when you press play.
 * RUN: GP1 A re-zeroes odometry to the Limelight fix and shows the move (or why it was skipped).
 * GP1 B turns turret aiming on/off (on at play): the turret, and the camera on it, follow the Hive Cell on the
 * robot's end of the Hive, the same Cell ShootSecondCheckAuto looks at from its check spots.
 * FTC Dashboard Camera card: the Limelight's own video (LimelightStreamSource), from INIT on.
 * Logcat tag Vision_Limelight: event=init/start/reset/upCell/tags, plus a state line every STATE_LOG_MS.
 */
@TeleOp(name = "LimeLightTest", group = "Check")
public class LimeLightTest extends KOpMode {
    public static final String TAG = "Vision_Limelight";
    static final long STATE_LOG_MS = 250;

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        DriveTrain.setInstanceNull();
        DriveTrain driveTrain = DriveTrain.getInstance(opModeUtilities);
        IMUModule.setInstanceNull();
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        Turret.setInstanceNull();
        Turret turret = Turret.getInstance(opModeUtilities);

        LimelightAprilTagCamera camera = new LimelightAprilTagCamera(opModeUtilities, allianceColor);
        AprilTagDetectionAction detection = new AprilTagDetectionAction(opModeUtilities, camera); // starts the camera once
        detection.setName("limelightTest");
        HiveStateDetectionAction hiveState = new HiveStateDetectionAction(detection, turret, allianceColor);
        // The Limelight's video on FTC Dashboard (Camera card), from INIT on.
        LimelightStreamSource stream = new LimelightStreamSource();
        FtcDashboard.getInstance().startCameraStream(stream, 0);
        KLog.d(TAG, () -> "event=init alliance=" + allianceColor);

        // null = same as TeleOp: keep the pose from the last auto, else CORNER_ZERO_POSITION.
        Position start = null;
        String startName = "auto pose / corner (like TeleOp)";
        while (opModeInInit()) {
            if (kGamePad1.isButtonXFirstPressed()) { start = null; startName = "auto pose / corner (like TeleOp)"; }
            if (kGamePad1.isDpadUpFirstPressed()) { start = FieldConfig.CORNER_ZERO_POSITION; startName = "near corner"; }
            if (kGamePad1.isDpadRightFirstPressed()) { start = FieldConfig.FAR_CORNER_ZERO_POSITION; startName = "far corner"; }
            if (kGamePad1.isDpadLeftFirstPressed()) { start = TwoTipSoloAuto.ROBOT_START_POS; startName = "ThreeTipSoloAuto start"; }
            if (kGamePad1.isDpadDownFirstPressed()) { start = ShootSecondAuto.ROBOT_START_POS; startName = "ShootSecondAuto start"; }
            detection.updateCheckDone(); // the camera can be checked before play (no odometry yet, so no fix)
            hiveState.updateCheckDone();
            telemetry.addLine("Pick start pose, then press play:");
            telemetry.addLine("  X auto pose/corner  ^ near corner  > far corner");
            telemetry.addLine("  < ThreeTip start  v ShootSecond start");
            telemetry.addData("start", "%s %s", startName, start == null ? "" : fmt(start));
            telemetry.addData("alliance", allianceColor);
            telemetry.addData("tags seen", camera.getLatestObservations().size());
            telemetry.update();
        }
        if (isStopRequested()) { camera.stop(); stream.close(); FtcDashboard.getInstance().stopCameraStream(); cleanupRobot(); return; }

        TurretAutoAlign turretAim = new TurretAutoAlign(opModeUtilities, turret); // null target = Cell on the robot's end
        boolean aiming = true;

        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule,
                start == null ? null : new Position(start));
        String startLog = startName;
        KLog.d(TAG, () -> "event=start startPose=" + startLog + " odometry=" + fmt(SharedData.getOdometryWheelIMUPosition()));

        String lastReset = "none yet";
        ResetOdometryToLimelight rezero = null;
        Position rezeroBefore = null;
        HiveStateDetectionAction.Cell lastUpCell = null;
        int lastTagCount = -1;
        long lastStateLog = 0;
        while (opModeIsActive()) {
            if (kGamePad1.isButtonBFirstPressed()) {
                aiming = !aiming;
                turretAim.setTurretRunMode(aiming ? TurretRunMode.RUN_USING_ODOMETRY : TurretRunMode.STOP);
                boolean on = aiming;
                KLog.d(TAG, () -> "event=aim on=" + on);
            }
            turretAim.updateCheckDone(); // the turret only moves while this is updated
            detection.updateCheckDone();
            hiveState.updateCheckDone();
            List<TagObservation> observations = camera.getLatestObservations();
            double fixAgeMs = SharedData.getLimelightFixAgeMs();
            boolean fixFresh = fixAgeMs <= AprilTagConfig.MAX_FIX_AGE_MS;
            double[] offset = SharedData.getLimelightOffset();
            HiveStateDetectionAction.Cell upCell = SharedData.getHiveUpCell();
            double upAgeMs = SharedData.getHiveUpCellAgeMs();
            Position odo = SharedData.getOdometryWheelIMUPosition();

            if (kGamePad1.isButtonAFirstPressed() && rezero == null) {
                rezeroBefore = odo;
                rezero = new ResetOdometryToLimelight(turret, true, "test");
            }
            if (rezero != null && rezero.updateCheckDone()) { // applies, rechecks once, then done
                RezeroDecision.RezeroResult r = rezero.getResult();
                Position after = SharedData.getOdometryWheelIMUPosition();
                lastReset = !r.applied ? "SKIPPED: " + r.reason
                        : String.format(Locale.US, "moved %.0f mm: %s -> %s (heading %s)", Math.hypot(after.getX() - rezeroBefore.getX(), after.getY() - rezeroBefore.getY()),
                        fmt(rezeroBefore), fmt(after), r.heading);
                String logged = lastReset;
                Position before = rezeroBefore;
                KLog.d(TAG, () -> "event=reset " + logged + " before=" + fmt(before) + " after=" + fmt(after));
                rezero = null;
            }
            if (upCell != lastUpCell) {
                HiveStateDetectionAction.Cell from = lastUpCell;
                KLog.d(TAG, () -> "event=upCell from=" + from + " to=" + upCell + " odometry=" + fmt(odo));
                lastUpCell = upCell;
            }
            if (observations.size() != lastTagCount) {
                KLog.d(TAG, () -> "event=tags count=" + observations.size() + " " + observations);
                lastTagCount = observations.size();
            }

            telemetry.addLine("GP1 A = re-zero odometry to the Limelight fix   GP1 B = turret aim on/off");
            telemetry.addData("turret aim", aiming
                    ? "ON at Cell " + (turretAim.getTargetPoint() == ShooterConfig.TARGET_POINT_1 ? "A" : "B")
                      + (turretAim.isWithinRange() ? " (aligned)" : " (turning)")
                    : "OFF (turret holds still)");
            telemetry.addData("start", startName);
            telemetry.addData("odometry", fmt(odo));
            telemetry.addData("turret", "%.1f deg %s", turret.getAngleDeg(), turret.isMoving() ? "MOVING (rezero skips)" : "still");
            telemetry.addLine("--- re-zero ---");
            VisionPose vision = SharedData.getVisionPose();
            if (vision == null || vision.pose == null) {
                telemetry.addData("vision pose", "no tags");
            } else {
                telemetry.addData("vision pose", "%s  (%d samples)", fmt(vision.pose), vision.samples);
                telemetry.addData("rezero would move", "x=%+.0f y=%+.0f dTheta=%+.1f deg", vision.pose.getX() - odo.getX(), vision.pose.getY() - odo.getY(),
                        Math.toDegrees(MathFunctions.angleWrapRad(vision.pose.getTheta() - odo.getTheta())));
            }
            telemetry.addData("last reset", lastReset);
            telemetry.addLine("--- goal state ---");
            telemetry.addData("Hive up cell", upCell == null ? "not seen" : String.format(Locale.US, "%s, %s%s", upCell, ms(upAgeMs),
                    upAgeMs > AprilTagConfig.HIVE_STATE_MAX_AGE_MS ? " (STALE for auto)" : ""));
            telemetry.addData("Hive tipping", SharedData.isHiveTipping());
            telemetry.addLine("--- tags (" + observations.size() + ") ---");
            for (TagObservation o : observations) {
                telemetry.addData("  tag " + o.getTagId(), "range %.0f  cam x=%.0f y=%.0f z=%.0f mm",
                        o.getGroundRangeMM(), o.getTagRelCamXMM(), o.getTagRelCamYMM(), o.getTagRelCamZMM());
            }
            telemetry.update();

            long now = System.currentTimeMillis();
            if (now - lastStateLog >= STATE_LOG_MS) {
                lastStateLog = now;
                KLog.d(TAG, () -> String.format(Locale.US,
                        "event=state odo=%s turretDeg=%.1f moving=%b tags=%d fixAgeMs=%.0f fix=%s offX=%.0f offY=%.0f upCell=%s upAgeMs=%.0f tipping=%b",
                        fmt(odo), turret.getAngleDeg(), turret.isMoving(), observations.size(), fixAgeMs,
                        fmt(SharedData.getLimelightGlobalPosition()), offset[0], offset[1], upCell, upAgeMs, SharedData.isHiveTipping()));
            }
        }
        camera.stop(); stream.close(); FtcDashboard.getInstance().stopCameraStream();
        cleanupRobot();
    }

    private static String ms(double ageMs) {
        return Double.isInfinite(ageMs) ? "never" : String.format(Locale.US, "%.0f ms ago", ageMs);
    }

    private static String fmt(Position p) {
        if (p == null) {
            return "none";
        }
        return String.format(Locale.US, "x=%.0f y=%.0f h=%.1f deg", p.getX(), p.getY(), Math.toDegrees(p.getTheta()));
    }
}
