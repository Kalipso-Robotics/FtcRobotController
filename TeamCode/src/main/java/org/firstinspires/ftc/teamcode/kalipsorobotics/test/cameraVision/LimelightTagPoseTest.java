package org.firstinspires.ftc.teamcode.kalipsorobotics.test.cameraVision;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.AprilTagDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction.FrameSnapshot;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero.RezeroDecision;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero.RezeroDecision.RezeroResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero.ResetOdometryToLimelight;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.FieldMap;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightAprilTagCamera;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagFix;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagObservation;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.VisionPose;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Limelight rezero check (spec 007, contracts/test-opmode-screen-and-logs.md). The real code path runs: the camera,
 * AprilTagDetectionAction and HiveStateDetectionAction (TagLocalizer + VisionWindow); this OpMode only reads and shows it.
 * The screen answers, top to bottom: can it rezero now / is vision right (vs odometry) / are the axes and maps right
 * (camera height and pitch) / which tag is odd.
 *
 * Starts at the TwoTip start (TwoTipSoloAuto.ROBOT_START_POS). The turret aims at the Hive by odometry from INIT to STOP,
 * unless B or LB / RB turns that off. Keep the robot still at INIT: the OctoQuad gyro calibrates first.
 * INIT: GP1 LB = BLUE, RB = RED. The field maps must be bundled (full Android Studio install), else INIT shows why and stops.
 * RUN:  A rezero (allowHeading = true)   B turret auto-aim on/off   LB / RB turret -/+10 deg (auto-aim off)
 *       Y clear the vision window
 * Logcat: grep KLog_Vision_ (Vision_Tag per tag, Vision_Frame per frame, Vision_Rezero per rezero).
 */
@Config
@TeleOp(name = "LimelightTagPoseTest", group = "Check")
public class LimelightTagPoseTest extends KOpMode {
    public static final String TAG_LOG = "Vision_Tag";
    public static final String FRAME_LOG = "Vision_Frame";
    static final double TURRET_STEP_DEG = 10;

    /**
     * TEMP, for testing: true = blue Hive only, whichever alliance is picked: every tag except 38-45 is dropped and the
     * turret aims at the blue goal. Live on the Dashboard.
     */
    public static boolean BLUE_TAGS_ONLY = true;

    // Sanity tolerances shown in brackets on the screen.
    static final double CAM_HEIGHT_TOL_MM = 40;
    static final double CAM_PITCH_TARGET_DEG = AprilTagConfig.CAM_PITCH_DEG;
    static final double CAM_PITCH_TOL_DEG = 3;

    private LimelightAprilTagCamera camera;
    private Turret turret;
    private boolean aiming = true;
    private ResetOdometryToLimelight rezero = null;
    private double rezeroSpeedMmS = 0;
    private String lastRezero = "none yet";
    private long lastLoggedFrame = -1;
    private int framesSinceClear = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        KLog.setDebug(true); // this test exists to be read back from logcat (KLog is off by default for matches)

        FieldMap fieldMap = FieldMap.tryLoad();
        if (fieldMap == null) {
            while (opModeInInit()) {
                telemetry.addLine("FIELD MAPS MISSING - cannot run");
                telemetry.addLine(String.valueOf(FieldMap.loadError));
                telemetry.addLine("Do a full install from Android Studio, then run again.");
                telemetry.update();
            }
            cleanupRobot();
            return;
        }

        DriveTrain.setInstanceNull();
        DriveTrain driveTrain = DriveTrain.getInstance(opModeUtilities);
        IMUModule.setInstanceNull();
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        Position start = TwoTipSoloAuto.ROBOT_START_POS;
        // Before the turret moves: this calibrates the OctoQuad gyro, which drifts if the robot shakes meanwhile.
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, new Position(start));
        Turret.setInstanceNull();
        turret = Turret.getInstance(opModeUtilities);

        camera = new LimelightAprilTagCamera(opModeUtilities, allianceColor) {
            @Override
            public List<TagObservation> getLatestObservations() {
                List<TagObservation> tags = super.getLatestObservations();
                if (!BLUE_TAGS_ONLY) return tags;
                List<TagObservation> blue = new ArrayList<>();
                for (TagObservation tag : tags) if (AprilTagConfig.ownCellOf(tag.getTagId(), AllianceColor.BLUE) != 0) blue.add(tag);
                return blue;
            }
        };
        camera.start(); // see tags during INIT; the detection action is made at play, once the alliance is picked

        TurretAutoAlign turretAim = new TurretAutoAlign(opModeUtilities, turret);
        turretAim.setTurretRunMode(TurretRunMode.RUN_USING_ODOMETRY); // auto-aim on from the start
        while (opModeInInit()) {
            aimAtGoal(turretAim);
            AllianceColor picked = kGamePad1.isLeftBumperFirstPressed() ? AllianceColor.BLUE
                    : kGamePad1.isRightBumperFirstPressed() ? AllianceColor.RED : null;
            if (picked != null) allianceColor = picked;
            List<TagObservation> obs = camera.getLatestObservations();
            telemetry.addLine("Put the robot at the TwoTip start, then press play:");
            telemetry.addData("start", fmt(start));
            telemetry.addData("alliance (LB blue / RB red)", allianceColor);
            telemetry.addData("tags seen", obs.size() + (BLUE_TAGS_ONLY ? "  (BLUE ONLY: aiming at the blue goal)" : ""));
            telemetry.update();
        }
        if (isStopRequested()) { camera.stop(); cleanupRobot(); return; }

        AprilTagDetectionAction detection = new AprilTagDetectionAction(opModeUtilities, camera);
        detection.setName("tagPoseTest");
        HiveStateDetectionAction hiveState = new HiveStateDetectionAction(detection, turret, allianceColor);

        while (opModeIsActive()) {
            handleButtons(turretAim);
            aimAtGoal(turretAim);
            detection.updateCheckDone();
            hiveState.updateCheckDone(); // TagLocalizer + VisionWindow -> SharedData.getVisionPose()
            if (rezero != null && rezero.updateCheckDone()) finishRezero();

            FrameSnapshot frame = hiveState.getLastFrame();
            if (frame != null && frame.frame != lastLoggedFrame) {
                lastLoggedFrame = frame.frame;
                if (!frame.fixes.isEmpty() && frame.robotStill) framesSinceClear++;
                logFrame(frame);
            }
            showScreen(frame);
        }
        camera.stop();
        cleanupRobot();
    }

    private void aimAtGoal(TurretAutoAlign turretAim) {
        turretAim.setTargetPoint(BLUE_TAGS_ONLY ? blueGoal(SharedData.getTargetPoint(), allianceColor) : null); // null = our own Hive
        turretAim.updateCheckDone();
    }

    /**
     * The blue Hive's Cell on the robot's end of the field, in our alliance's frame. BLUE: our own target. RED: the blue
     * Hive is ours turned 180 deg about the field center, so our high-y Cell A's neighbor is blue's Cell B, and the reverse.
     */
    static Point blueGoal(Point ownTarget, AllianceColor alliance) {
        if (alliance == AllianceColor.BLUE) return ownTarget;
        Point blueCell = ownTarget == ShooterConfig.TARGET_POINT_1 ? ShooterConfig.TARGET_POINT_2 : ShooterConfig.TARGET_POINT_1;
        return new Point(FieldConfig.FIELD_MM - blueCell.getX(), FieldConfig.FIELD_MM - blueCell.getY());
    }

    // ---- buttons ----

    private void handleButtons(TurretAutoAlign turretAim) {
        if (kGamePad1.isButtonBFirstPressed()) {
            aiming = !aiming;
            turretAim.setTurretRunMode(aiming ? TurretRunMode.RUN_USING_ODOMETRY : TurretRunMode.STOP);
        }
        double nudge = kGamePad1.isLeftBumperFirstPressed() ? -TURRET_STEP_DEG : kGamePad1.isRightBumperFirstPressed() ? TURRET_STEP_DEG : 0;
        if (nudge != 0) {
            aiming = false; // manual wins
            turretAim.setTurretRunMode(TurretRunMode.STOP);
            turret.setAngleDeg(turret.getAngleDeg() + nudge);
        }
        if (kGamePad1.isButtonYFirstPressed()) {
            SharedData.clearVisionWindow();
            framesSinceClear = 0;
        }
        if (kGamePad1.isButtonAFirstPressed() && rezero == null) {
            Velocity v = SharedData.peekOdometryWheelIMUVelocity();
            rezeroSpeedMmS = Math.hypot(v.getX(), v.getY()) * 1000;
            rezero = new ResetOdometryToLimelight(turret, true, "test");
        }
    }

    private void finishRezero() {
        lastRezero = rezeroText(rezero.getResult(), rezeroSpeedMmS);
        rezero = null;
        framesSinceClear = 0;
    }

    /** "APPLIED x/y/θ moved 14 mm 1.1°" or "SKIPPED robotMoving (34 mm/s)". */
    static String rezeroText(RezeroResult r, double speedMmS) {
        if (r == null) return "none yet";
        if (!r.applied) {
            String why = r.reason.name();
            return "SKIPPED " + why + (r.reason == RezeroDecision.Reason.ROBOT_MOVING
                    ? String.format(Locale.US, " (%.0f mm/s)", speedMmS) : "");
        }
        double mm = Math.hypot(r.to.getX() - r.from.getX(), r.to.getY() - r.from.getY());
        double deg = Math.toDegrees(MathFunctions.angleWrapRad(r.to.getTheta() - r.from.getTheta()));
        return String.format(Locale.US, "APPLIED x/y%s  moved %.0f mm %.1f°  (heading %s, rewrites %d)",
                r.heading.name().equals("APPLIED") ? "/θ" : "", mm, deg, r.heading, r.rewrites);
    }

    // ---- screen: one method per block ----

    private void showScreen(FrameSnapshot frame) {
        Position odo = SharedData.getOdometryWheelIMUPosition();
        VisionPose vision = SharedData.getVisionPose();
        statusBlock(frame);
        resultBlock(odo, vision, frame);
        sanityBlock(vision, frame);
        perTagBlock(vision, frame);
        footerBlock();
        telemetry.update();
    }

    private void statusBlock(FrameSnapshot frame) {
        boolean robotStill = frame == null || frame.robotStill;
        telemetry.addLine(String.format(Locale.US, " LIMELIGHT REZERO  %s   turret %s %+.1f° %s   robot %s", allianceColor,
                aiming ? "AUTO" : "MANUAL", turret.getAngleDeg(), turret.isMoving() ? "MOVING" : "still", robotStill ? "still" : "MOVING"));
        if (BLUE_TAGS_ONLY) telemetry.addLine(" BLUE ONLY: tags 38-45, aiming at the blue goal");
    }

    private void resultBlock(Position odo, VisionPose vision, FrameSnapshot frame) {
        telemetry.addLine(" ── RESULT ──────────────────────────────");
        telemetry.addLine("odometry   " + xyDeg(odo));
        if (frame != null && !frame.robotStill) {
            telemetry.addLine("vision     waiting: robot moving");
            return;
        }
        if (vision == null || vision.pose == null) {
            telemetry.addLine("vision     no tags");
            return;
        }
        int tags = frame == null ? 0 : usable(frame);
        telemetry.addLine(String.format(Locale.US, "vision     %s   %d tags · %d frames · %d samples", xyDeg(vision.pose), tags, framesSinceClear, vision.samples));
        if (vision.poseOdoHeading != null) { // what x/y a rezero writes when the vision heading is NOT applied
            telemetry.addLine(String.format(Locale.US, "vision@odoθ x %.0f  y %.0f   (x/y with odometry's heading)",
                    vision.poseOdoHeading.getX(), vision.poseOdoHeading.getY()));
        }
        double dx = vision.pose.getX() - odo.getX(), dy = vision.pose.getY() - odo.getY();
        double dDeg = Math.toDegrees(MathFunctions.angleWrapRad(vision.pose.getTheta() - odo.getTheta()));
        telemetry.addLine(String.format(Locale.US, "error      dx %+.0f   dy %+.0f   dθ %+.1f°   %s (<%.0f mm, <%.0f°)", dx, dy, dDeg,
                TagPoseScreen.pass(dx, dy, dDeg) ? "PASS" : "FAIL", TagPoseScreen.PASS_MM, TagPoseScreen.PASS_DEG));
    }

    private void sanityBlock(VisionPose vision, FrameSnapshot frame) {
        telemetry.addLine(" ── SANITY (should match the robot) ─────");
        double z = Double.NaN, pitch = Double.NaN;
        if (frame != null) {
            double sz = 0, sp = 0;
            int n = 0;
            for (TagFix f : frame.fixes) {
                if (f.camInField == null) continue;
                sz += f.camZMm;
                sp += f.camPitchDeg;
                n++;
            }
            if (n > 0) { z = sz / n; pitch = sp / n; }
        }
        telemetry.addLine(String.format(Locale.US, "camera height  %s mm  (%.0f ±%.0f)  %s   camera pitch %s° (%.0f ±%.0f) %s",
                num(z, "%.0f"), AprilTagConfig.CAM_HEIGHT_MM, CAM_HEIGHT_TOL_MM, TagPoseScreen.mark(z, AprilTagConfig.CAM_HEIGHT_MM, CAM_HEIGHT_TOL_MM),
                num(pitch, "%.1f"), CAM_PITCH_TARGET_DEG, CAM_PITCH_TOL_DEG, TagPoseScreen.mark(pitch, CAM_PITCH_TARGET_DEG, CAM_PITCH_TOL_DEG)));
        if (vision != null && vision.pose != null) {
            telemetry.addLine(String.format(Locale.US, "spread         %.0f mm · %.1f°  (<%.0f mm, <%.0f°) %s", vision.spreadMm, vision.spreadDeg,
                    AprilTagConfig.REZERO_MAX_SPREAD_MM, AprilTagConfig.REZERO_MAX_SPREAD_DEG,
                    TagPoseScreen.markMax(vision.spreadMm, AprilTagConfig.REZERO_MAX_SPREAD_MM).equals("✓")
                            && TagPoseScreen.markMax(vision.spreadDeg, AprilTagConfig.REZERO_MAX_SPREAD_DEG).equals("✓") ? "✓" : "✗"));
        } else {
            telemetry.addLine("spread         —");
        }
        telemetry.addLine(frame == null ? "solve          —" : String.format(Locale.US, "solve          %.2f ms/frame", frame.solveUs / 1000.0));
    }

    private void perTagBlock(VisionPose vision, FrameSnapshot frame) {
        telemetry.addLine(" ── PER TAG (this frame) ────────────────");
        telemetry.addLine("id  pose  dist   tag h  cam z  robot x    y     θ     vs median   (* used for rezero, x flipped/off-quadrant)");
        if (frame == null) return;
        for (TagFix f : frame.fixes) {
            String head = String.format(Locale.US, "%d%s %-5s %.2fm  %s", f.id, f.usedForPose ? "*" : f.rejected != null ? "x" : " ", poseName(f.status), f.distM, num(f.tagHeightMm, "%.0f"));
            if (f.robotInField == null) {
                telemetry.addLine(head + "   —");
                continue;
            }
            Position r = f.robotInField;
            String vs = "";
            if (vision != null && vision.pose != null) {
                vs = String.format(Locale.US, "  %+.0f mm  %+.1f°", Math.hypot(r.getX() - vision.pose.getX(), r.getY() - vision.pose.getY()),
                        Math.toDegrees(MathFunctions.angleWrapRad(r.getTheta() - vision.pose.getTheta())));
            }
            telemetry.addLine(String.format(Locale.US, "%s  %.0f   %.0f  %.0f  %.1f°%s", head, f.camZMm, r.getX(), r.getY(), Math.toDegrees(r.getTheta()), vs));
        }
    }

    private void footerBlock() {
        telemetry.addLine(" ── A rezero · B auto-aim · LB/RB turret ∓10° · Y clear ──");
        telemetry.addLine("last rezero: " + (rezero != null ? "running…" : lastRezero));
    }

    // ---- logs ----

    private void logFrame(FrameSnapshot frame) {
        VisionPose v = SharedData.getVisionPose();
        Position odo = frame.odometry;
        int used = 0, between = 0;
        for (TagFix f : frame.fixes) {
            if (f.robotInField != null) used++;
            if (f.status == TagFix.Status.BETWEEN) between++;
        }
        final int usedN = used, betweenN = between;
        double turretDeg = Math.toDegrees(frame.fixes.isEmpty() ? turret.getAngleRad() : frame.fixes.get(0).turretRad);
        for (TagFix f : frame.fixes) logTag(f, frame, odo, turretDeg);
        boolean has = v != null && v.pose != null;
        KLog.d(FRAME_LOG, () -> String.format(Locale.US,
                "frame=%d tags=%d used=%d between=%d turretStill=%d robotStill=%d samples=%d visX=%s visY=%s visDeg=%s visXp=%s visYp=%s visXo=%s visYo=%s spreadMm=%s spreadDeg=%s odoX=%.0f odoY=%.0f odoDeg=%.1f solveUs=%d",
                frame.frame, frame.fixes.size(), usedN, betweenN, frame.turretStill ? 1 : 0, frame.robotStill ? 1 : 0, v == null ? 0 : v.samples,
                has ? num(v.pose.getX(), "%.0f") : "-", has ? num(v.pose.getY(), "%.0f") : "-", has ? num(Math.toDegrees(v.pose.getTheta()), "%.1f") : "-",
                has ? num(v.poseP.getX(), "%.0f") : "-", has ? num(v.poseP.getY(), "%.0f") : "-",
                has && v.poseOdoHeading != null ? num(v.poseOdoHeading.getX(), "%.0f") : "-",
                has && v.poseOdoHeading != null ? num(v.poseOdoHeading.getY(), "%.0f") : "-",
                has ? num(v.spreadMm, "%.0f") : "-", has ? num(v.spreadDeg, "%.1f") : "-",
                odo.getX(), odo.getY(), Math.toDegrees(odo.getTheta()), frame.solveUs));
    }

    private static void logTag(TagFix f, FrameSnapshot frame, Position odo, double turretDeg) {
        Position cam = f.camInField, r = f.robotInField;
        String err = r == null ? "-" : TagPoseScreen.errPct(r.getX(), r.getY(), r.getTheta(), odo.getX(), odo.getY(), odo.getTheta(), f.distM * 1000);
        KLog.d(TAG_LOG, () -> String.format(Locale.US,
                "id=%d ours=%d pose=%s dist=%.2f tagH=%s camZ=%s camPitch=%s camX=%s camY=%s camDeg=%s robotX=%s robotY=%s robotDeg=%s errPct=%s rezero=%d rej=%s turretDeg=%.1f frame=%d",
                f.id, f.ours ? 1 : 0, f.status, f.distM, num(f.tagHeightMm, "%.0f"), num(f.camZMm, "%.0f"), num(f.camPitchDeg, "%.1f"),
                cam == null ? "-" : num(cam.getX(), "%.0f"), cam == null ? "-" : num(cam.getY(), "%.0f"), cam == null ? "-" : num(Math.toDegrees(cam.getTheta()), "%.1f"),
                r == null ? "-" : num(r.getX(), "%.0f"), r == null ? "-" : num(r.getY(), "%.0f"), r == null ? "-" : num(Math.toDegrees(r.getTheta()), "%.1f"),
                err, f.usedForPose ? 1 : 0, f.rejected == null ? "-" : f.rejected, turretDeg, frame.frame));
    }

    // ---- small helpers ----

    private static int usable(FrameSnapshot frame) {
        int n = 0;
        for (TagFix f : frame.fixes) if (f.robotInField != null) n++;
        return n;
    }

    private static String poseName(TagFix.Status s) {
        return s == TagFix.Status.BETWEEN ? "BETW" : s == TagFix.Status.UNKNOWN_ID ? "?" : s.name();
    }

    /** "—" for NaN, else the formatted number. */
    private static String num(double v, String format) {
        return Double.isNaN(v) ? "—" : String.format(Locale.US, format, v);
    }

    private static String xyDeg(Position p) {
        return String.format(Locale.US, "x %.0f  y %.0f  θ %.1f°", p.getX(), p.getY(), Math.toDegrees(p.getTheta()));
    }

    private static String fmt(Position p) {
        return p == null ? "none" : String.format(Locale.US, "x=%.0f y=%.0f h=%.1f deg", p.getX(), p.getY(), Math.toDegrees(p.getTheta()));
    }
}
