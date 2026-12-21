package org.firstinspires.ftc.teamcode.kalipsorobotics.test.cameraVision;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamServer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.AprilTagDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightAprilTagCamera;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagObservation;

import java.util.Locale;

/**
 * Hive check: runs AprilTagDetectionAction (sees the tags) and HiveStateDetectionAction (works out the Hive state
 * and saves it to SharedData), and shows which Cell is up. Move the robot by hand and point the camera at the Hive.
 * Works from INIT on; there is nothing extra to do after play.
 *
 * Pick the alliance and the Cell the camera looks at (the up/down check is done on that Cell) on GP1:
 *   Y = RED Cell A    B = RED Cell B    X = BLUE Cell A    A = BLUE Cell B
 * Every pick starts over with Cell B DOWN (so Cell A up). The test starts on RED Cell A.
 * Video (from INIT on): FTC Dashboard Camera card, or Driver Station menu > Camera Stream (tap to refresh).
 * Same picture as AprilTagDetectionTest: a box and a purple ID on every tag.
 */
@TeleOp(name = "HiveDetectionTest", group = "Check")
public class HiveDetectionTest extends KOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE); // columns line up on the Driver Station
        Turret.setInstanceNull();
        Turret turret = Turret.getInstance(opModeUtilities); // the camera sits on it: its angle is part of the math

        // Sees the tags. Started once; the Limelight uses the same pipeline for both alliances.
        AprilTagDetectionAction detection = new AprilTagDetectionAction(opModeUtilities, allianceColor);
        // Turns those tags into the Hive state on SharedData. Made again on every pick.
        allianceColor = AllianceColor.RED;
        HiveStateDetectionAction.Cell lookCell = HiveStateDetectionAction.Cell.A; // default: RED Cell A
        HiveStateDetectionAction hiveState = newHiveState(detection, turret, lookCell);

        // The Limelight's video with a box on every tag (the same picture as AprilTagDetectionTest).
        Limelight3A limelight = ((LimelightAprilTagCamera) detection.getCamera()).getLimelight();
        AprilTagDetectionCalibrationTest.TagBoxStream stream = new AprilTagDetectionCalibrationTest.TagBoxStream();
        CameraStreamServer.getInstance().setSource(stream);      // Driver Station "Camera Stream"
        FtcDashboard.getInstance().startCameraStream(stream, 20); // Dashboard Camera card (20 fps cap)

        while (opModeInInit() || opModeIsActive()) {
            // ---- Pick: alliance + the Cell the camera looks at ----
            AllianceColor pickedAlliance = null;
            HiveStateDetectionAction.Cell pickedCell = null;
            if (kGamePad1.isButtonYFirstPressed()) { pickedAlliance = AllianceColor.RED;  pickedCell = HiveStateDetectionAction.Cell.A; }
            if (kGamePad1.isButtonBFirstPressed()) { pickedAlliance = AllianceColor.RED;  pickedCell = HiveStateDetectionAction.Cell.B; }
            if (kGamePad1.isButtonXFirstPressed()) { pickedAlliance = AllianceColor.BLUE; pickedCell = HiveStateDetectionAction.Cell.A; }
            if (kGamePad1.isButtonAFirstPressed()) { pickedAlliance = AllianceColor.BLUE; pickedCell = HiveStateDetectionAction.Cell.B; }
            boolean somethingPicked = pickedAlliance != null;
            if (somethingPicked) {
                allianceColor = pickedAlliance;
                lookCell = pickedCell;
                hiveState = newHiveState(detection, turret, lookCell); // starts over: Cell B down
            }

            // ---- Run the two actions ----
            detection.updateCheckDone();
            hiveState.updateCheckDone();
            stream.result = limelight.getLatestResult(); // which boxes to draw on the video

            // ---- Telemetry ----
            HiveStateDetectionAction.Cell upCell = SharedData.getHiveUpCell();
            double readAgeMs = SharedData.getHiveUpCellAgeMs();
            String readAge = Double.isInfinite(readAgeMs) ? "never" : String.format(Locale.US, "%.1f s ago", readAgeMs / 1000);

            telemetry.addLine("====== HIVE STATE ======");
            telemetry.addLine("PICKED:   " + allianceColor + " Cell " + lookCell);
            telemetry.addLine("UP CELL:  " + (upCell == null ? "UNKNOWN" : upCell));
            telemetry.addLine("tipping:  " + (SharedData.isHiveTipping() ? "YES" : "no"));
            telemetry.addLine("from:     " + SharedData.getHiveUpCellSource());
            telemetry.addLine("read:     " + readAge);
            telemetry.addLine("");
            telemetry.addLine("====== TAGS SEEN ======");
            telemetry.addLine("Cell A:   " + seen(detection, AprilTagConfig.cellATagIds(allianceColor)));
            telemetry.addLine("Cell B:   " + seen(detection, AprilTagConfig.cellBTagIds(allianceColor)));
            telemetry.addLine("all tags: " + detection.getLatestTags().size());
            telemetry.addLine("");
            telemetry.addLine("====== PICK (GP1) ======");
            telemetry.addLine("Y = RED Cell A");
            telemetry.addLine("B = RED Cell B");
            telemetry.addLine("X = BLUE Cell A");
            telemetry.addLine("A = BLUE Cell B");
            telemetry.addLine("Every pick: Cell B starts DOWN");
            telemetry.update();
        }

        FtcDashboard.getInstance().stopCameraStream();
        CameraStreamServer.getInstance().setSource(null);
        stream.video.close();
        detection.setEnabled(false); // stops the Limelight
        cleanupRobot();
    }

    /**
     * A fresh Hive state action for the current alliance, looking at lookCell. Cell B always starts DOWN (so Cell A
     * is up).
     */
    private HiveStateDetectionAction newHiveState(AprilTagDetectionAction detection, Turret turret,
                                                  HiveStateDetectionAction.Cell lookCell) {
        SharedData.resetHiveState(HiveStateDetectionAction.Cell.A); // start: B down = A up
        SharedData.startHiveLook(lookCell);                         // the Cell the check is done on
        HiveStateDetectionAction hiveState = new HiveStateDetectionAction(detection, turret, allianceColor);
        hiveState.setName("hiveDetectionTest");
        return hiveState;
    }

    /** Which of these tag ids are in the newest frame, e.g. "30 31 -- 33  (3/4)". */
    private static String seen(AprilTagDetectionAction detection, int[] ids) {
        StringBuilder line = new StringBuilder();
        int count = 0;
        for (int id : ids) {
            boolean inFrame = false;
            for (TagObservation tag : detection.getLatestTags()) {
                if (tag.getTagId() == id) inFrame = true;
            }
            line.append(inFrame ? String.format(Locale.US, "%2d ", id) : "-- ");
            if (inFrame) count++;
        }
        return line.append(String.format(Locale.US, " (%d/%d)", count, ids.length)).toString();
    }
}
