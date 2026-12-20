package org.firstinspires.ftc.teamcode.kalipsorobotics.test.cameraVision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.AprilTagDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.ShootSecondAuto;
import org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.ResetOdometryToLimelight;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.ResetOdometryToPos;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction.TagDetail;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightAprilTagCamera;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagObservation;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Re-zero check, one tag at a time. For every Limelight frame it runs the SAME math the re-zero uses
 * (HiveStateDetectionAction.solve, with per-tag details turned on) and shows, per tag:
 *   camera frame xyz -> height (up/down band) -> tag in robot frame -> tag's field spot -> robot x/y that tag says,
 * plus how far that robot x/y is from odometry and from the frame average (spread > MAX_TAG_SPREAD_MM drops the frame).
 * Per-tag running mean / spread of the robot x/y over the session shows which tag is biased.
 *
 * Push the robot by hand onto a known spot (or start at one), then compare.
 * INIT: GP1 X auto pose/corner, dpad up near corner, right far corner, left TwoTipSolo start, down ShootSecond start.
 *       GP1 LB = BLUE, RB = RED (which tags our code uses; the Limelight pipeline is the same for both).
 * RUN:  GP1 dpad = set odometry to an exact constant pose (ResetOdometryToPos), same mapping as INIT:
 *         up near corner, right far corner, left TwoTipSolo start, down ShootSecond start
 *       GP1 A = re-zero odometry to the Limelight's windowed fix (real ResetOdometryToLimelight)
 *       GP1 LB / RB = turret -/+ 5 deg, X = turret 0 (point the camera at the tags yourself)
 *       GP1 B = turret auto-aim on/off (off at play; aims by odometry, so it is only right once odometry is)
 *       GP1 Y = clear the per-tag deltas
 * Logcat tag Vision_TagPose: event=frame (one per new frame), event=tag (one per tag per frame), event=odoSet (dpad),
 * event=reset (A).
 * Logcat tag Vision_TagDelta: the per-tag delta list (tag's robot x/y minus odometry, mean and spread, plus the tag
 * heading minus odometry heading). Written every STATS_LOG_MS, and as reason=final at stop / before every clear
 * (Y, a dpad set, an applied A rezero): grep reason=final for the end-of-run list.
 */
@TeleOp(name = "LimelightTagPoseTest", group = "Check")
public class LimelightTagPoseTest extends KOpMode {
    public static final String TAG = "Vision_TagPose";
    public static final String DELTA_TAG = "Vision_TagDelta";
    static final long STATS_LOG_MS = 1000;
    static final double TURRET_STEP_DEG = 5;

    /**
     * Running mean / spread of one tag's delta from odometry: (dX, dY) mm = robot x/y the tag says minus odometry,
     * dH deg = tagHeadingDeg minus odometry heading. Also the mean camera-to-tag range, for the % columns.
     */
    static final class TagStats {
        int n;
        int sinceLog;      // samples since the last Vision_TagDelta periodic line
        long lastSeenMs;   // wall clock of the last sample
        double sumX, sumY, sumH, sumXX, sumYY, sumHH, sumR;

        void add(double x, double y, double h, double rangeMm) {
            n++;
            sinceLog++;
            lastSeenMs = System.currentTimeMillis();
            sumX += x;
            sumY += y;
            sumH += h;
            sumXX += x * x;
            sumYY += y * y;
            sumHH += h * h;
            sumR += rangeMm;
        }

        double meanX() { return sumX / n; }
        double meanY() { return sumY / n; }
        double meanH() { return sumH / n; }
        double meanR() { return sumR / n; }
        double sdX() { return Math.sqrt(Math.max(0, sumXX / n - meanX() * meanX())); }
        double sdY() { return Math.sqrt(Math.max(0, sumYY / n - meanY() * meanY())); }
        double sdH() { return Math.sqrt(Math.max(0, sumHH / n - meanH() * meanH())); }
    }

    /** Camera-to-tag distance (3D), mm: what vision error grows with, so the % deltas are against it. */
    static double rangeMm(TagDetail d) {
        return Math.sqrt(d.camRightMM * d.camRightMM + d.camDownMM * d.camDownMM + d.camOutMM * d.camOutMM);
    }

    /**
     * Deltas as % of range: dX, dY = 100 * mm / range; dHeading = 100 * tan(dH), the sideways miss that heading error
     * gives at that range (1 deg ~ 1.7 %). Same unit for all three, so tags at different ranges compare.
     */
    public static String pctOfRange(double dxMm, double dyMm, double dhDeg, double rangeMm) {
        return String.format(Locale.US, "(%+.1f%%, %+.1f%%, %+.1f%%)",
                100 * dxMm / rangeMm, 100 * dyMm / rangeMm, 100 * Math.tan(Math.toRadians(dhDeg)));
    }

    /**
     * Robot heading ONE tag gives, assuming the robot x/y is the odometry x/y (true when parked on a dpad spot):
     * field direction odometry -> tag, minus the direction to the tag in the robot frame (camera -> turret -> robot,
     * turret angle included). Same convention as HiveStateDetectionAction: field = R(heading) * robot. Returned as
     * that heading minus the odometry heading, in degrees.
     */
    public static double tagHeadingDeltaDeg(TagDetail d, Position odo) {
        double fieldDir = Math.atan2(d.tagFieldYMM - odo.getY(), d.tagFieldXMM - odo.getX());
        double robotDir = Math.atan2(d.tagInRobotYMM, d.tagInRobotXMM);
        return Math.toDegrees(MathFunctions.angleWrapRad(fieldDir - robotDir - odo.getTheta()));
    }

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
        camera.start(); // see tags during INIT; the detection action is made at play, once the alliance is picked
        KLog.d(TAG, () -> "event=init alliance=" + allianceColor);

        Position start = null;
        String startName = "auto pose / corner (like TeleOp)";
        while (opModeInInit()) {
            if (kGamePad1.isButtonXFirstPressed()) { start = null; startName = "auto pose / corner (like TeleOp)"; }
            if (kGamePad1.isDpadUpFirstPressed()) { start = FieldConfig.CORNER_ZERO_POSITION; startName = "near corner"; }
            if (kGamePad1.isDpadRightFirstPressed()) { start = FieldConfig.FAR_CORNER_ZERO_POSITION; startName = "far corner"; }
            if (kGamePad1.isDpadLeftFirstPressed()) { start = TwoTipSoloAuto.ROBOT_START_POS; startName = "TwoTipSoloAuto start"; }
            if (kGamePad1.isDpadDownFirstPressed()) { start = ShootSecondAuto.ROBOT_START_POS; startName = "ShootSecondAuto start"; }
            AllianceColor picked = kGamePad1.isLeftBumperFirstPressed() ? AllianceColor.BLUE
                    : kGamePad1.isRightBumperFirstPressed() ? AllianceColor.RED : null;
            if (picked != null && picked != allianceColor) {
                allianceColor = picked; // one Limelight pipeline for both alliances: only our code's tag choice changes
                KLog.d(TAG, () -> "event=alliance to=" + picked);
            }
            List<TagObservation> obs = camera.getLatestObservations();
            telemetry.addLine("Pick start pose, then press play:");
            telemetry.addLine("  X auto pose/corner  ^ near corner  > far corner");
            telemetry.addLine("  < TwoTipSolo start  v ShootSecond start");
            telemetry.addData("start", "%s %s", startName, start == null ? "" : fmt(start));
            telemetry.addData("alliance (LB blue / RB red)", allianceColor);
            telemetry.addData("limelight", limelightStatus(camera));
            StringBuilder ids = new StringBuilder();
            for (TagObservation o : obs) ids.append(o.getTagId()).append(' ');
            telemetry.addData("tags seen", "%d  [ %s]", obs.size(), ids);
            telemetry.update();
        }
        if (isStopRequested()) { camera.stop(); cleanupRobot(); return; }

        AprilTagDetectionAction detection = new AprilTagDetectionAction(opModeUtilities, camera);
        detection.setName("tagPoseTest");
        HiveStateDetectionAction hiveState = new HiveStateDetectionAction(detection, turret, allianceColor);

        TurretAutoAlign turretAim = new TurretAutoAlign(opModeUtilities, turret);
        boolean aiming = false;
        turretAim.setTurretRunMode(TurretRunMode.STOP);

        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule,
                start == null ? null : new Position(start));
        String startLog = startName;
        KLog.d(TAG, () -> "event=start startPose=" + startLog + " odometry=" + fmt(SharedData.getOdometryWheelIMUPosition()));

        Map<Integer, TagStats> stats = new TreeMap<>();
        TagStats headingStats = new TagStats(); // whole-frame heading (2+ tags): h = frame heading minus odometry (deg)
        List<TagDetail> details = new ArrayList<>();
        HiveStateDetectionAction.Fix frameFix = null;
        Position odoAtFrame = SharedData.getOdometryWheelIMUPosition();
        double turretDegAtFrame = turret.getAngleDeg();
        double maxSpread = 0;
        long lastFrameId = -1;
        double lastLlTs = Double.NaN, llFrameMs = Double.NaN, llPipelineMs = Double.NaN, llCaptureMs = Double.NaN;
        Map<Integer, LLResultTypes.FiducialResult> raw = new TreeMap<>(); // Limelight's own per-tag data, this frame
        long frameCount = 0;
        long lastStatsLog = 0;
        String lastReset = "none yet";
        ResetOdometryToPos pendingSet = null; // ResetOdometryToPos retries over a few loops until the pose lands
        String pendingSetName = null;

        while (opModeIsActive()) {
            if (kGamePad1.isButtonBFirstPressed()) {
                aiming = !aiming;
                turretAim.setTurretRunMode(aiming ? TurretRunMode.RUN_USING_ODOMETRY : TurretRunMode.STOP);
                boolean on = aiming;
                KLog.d(TAG, () -> "event=aim on=" + on);
            }
            // dpad: odometry to an exact constant pose. Read every button every loop (first-press state).
            boolean dUp = kGamePad1.isDpadUpFirstPressed();
            boolean dRight = kGamePad1.isDpadRightFirstPressed();
            boolean dLeft = kGamePad1.isDpadLeftFirstPressed();
            boolean dDown = kGamePad1.isDpadDownFirstPressed();
            Position setTo = null;
            String setName = null;
            if (dUp) { setTo = FieldConfig.CORNER_ZERO_POSITION; setName = "near corner"; }
            if (dRight) { setTo = FieldConfig.FAR_CORNER_ZERO_POSITION; setName = "far corner"; }
            if (dLeft) { setTo = TwoTipSoloAuto.ROBOT_START_POS; setName = "TwoTipSolo start"; }
            if (dDown) { setTo = ShootSecondAuto.ROBOT_START_POS; setName = "ShootSecond start"; }
            if (setTo != null) {
                Position before = SharedData.getOdometryWheelIMUPosition();
                Position target = new Position(setTo);
                pendingSet = new ResetOdometryToPos(target);
                pendingSetName = setName;
                String n = setName;
                KLog.d(TAG, () -> "event=odoSet to=" + n + " target=" + fmt(target) + " before=" + fmt(before));
            }
            if (pendingSet != null && pendingSet.updateCheckDone()) {
                Position now = SharedData.getOdometryWheelIMUPosition();
                lastReset = "SET to " + pendingSetName + ": " + fmt(now);
                String logged = lastReset;
                KLog.d(TAG, () -> "event=odoSetDone " + logged);
                pendingSet = null;
                // deltas are against odometry: the ones from before the set mean nothing now
                logDeltaSummary("final", "before odoSet " + pendingSetName, stats, headingStats, now);
                stats.clear();
                headingStats = new TagStats();
            }

            double nudge = kGamePad1.isLeftBumperFirstPressed() ? -TURRET_STEP_DEG
                    : kGamePad1.isRightBumperFirstPressed() ? TURRET_STEP_DEG : 0;
            boolean center = kGamePad1.isButtonXFirstPressed();
            if (nudge != 0 || center) {
                aiming = false; // manual wins
                turretAim.setTurretRunMode(TurretRunMode.STOP);
                turret.setAngleDeg(center ? 0 : turret.getAngleDeg() + nudge);
                double deg = turret.getAngleDeg();
                KLog.d(TAG, () -> String.format(Locale.US, "event=turretManual deg=%.1f clamped=%b", deg, turret.isClamped()));
            }
            if (kGamePad1.isButtonYFirstPressed()) {
                logDeltaSummary("final", "Y pressed", stats, headingStats, SharedData.getOdometryWheelIMUPosition());
                stats.clear();
                headingStats = new TagStats();
                KLog.d(TAG, "event=statsCleared");
            }
            turretAim.updateCheckDone();
            detection.updateCheckDone();
            hiveState.updateCheckDone(); // the real windowed fix -> SharedData

            // ---- per-tag breakdown, once per new Limelight frame ----
            // One Limelight result per frame: our observations AND its raw numbers come from the same capture.
            LLResult llResult = camera.getLimelight().getLatestResult();
            long frameId = llResult == null ? -1 : Double.doubleToLongBits(llResult.getTimestamp());
            if (frameId != -1 && frameId != lastFrameId) {
                lastFrameId = frameId;
                double llTs = llResult.getTimestamp();
                if (!Double.isNaN(lastLlTs)) llFrameMs = llTs - lastLlTs;
                lastLlTs = llTs;
                llPipelineMs = llResult.getTargetingLatency();
                llCaptureMs = llResult.getCaptureLatency();
                raw = new TreeMap<>();
                for (LLResultTypes.FiducialResult f : llResult.getFiducialResults()) raw.put(f.getFiducialId(), f);
                List<TagObservation> observations = camera.observationsFrom(llResult);
                odoAtFrame = SharedData.getOdometryWheelIMUPosition();
                turretDegAtFrame = turret.getAngleDeg();
                boolean turretMoving = turret.isMoving();
                details = new ArrayList<>();
                frameFix = HiveStateDetectionAction.solve(observations, odoAtFrame.getTheta(), turret.getAngleRad(), allianceColor, details);
                frameCount++;
                String rawIds = raw.keySet().toString();
                double fMs = llFrameMs, pMs = llPipelineMs;
                long staleMs = llResult.getStaleness();
                if (observations.isEmpty()) {
                    long nEmpty = frameCount;
                    KLog.d(TAG, () -> String.format(Locale.US,
                            "event=frame n=%d tags=0 llIds=%s llValid=%b llFrameMs=%.0f llPipelineMs=%.0f llStaleMs=%d (no usable tag in this frame)",
                            nEmpty, rawIds, llResult.isValid(), fMs, pMs, staleMs));
                } else {
                    double[] avg = averageOfUsed(details);
                    maxSpread = 0;
                    for (TagDetail d : details) {
                        if (d.status != TagDetail.Status.USED) continue;
                        maxSpread = Math.max(maxSpread, Math.hypot(d.robotXMM - avg[0], d.robotYMM - avg[1]));
                        if (!turretMoving) {
                            stats.computeIfAbsent(d.id, k -> new TagStats())
                                    .add(d.robotXMM - odoAtFrame.getX(), d.robotYMM - odoAtFrame.getY(), tagHeadingDeltaDeg(d, odoAtFrame), rangeMm(d));
                        }
                    }
                    if (!turretMoving && frameFix.robot != null && frameFix.hasHeading()) {
                        headingStats.add(0, 0, Math.toDegrees(MathFunctions.angleWrapRad(frameFix.headingRad - odoAtFrame.getTheta())), 0);
                    }
                    long n = frameCount;
                    HiveStateDetectionAction.Fix f = frameFix;
                    Position odo = odoAtFrame;
                    double tDeg = turretDegAtFrame, spread = maxSpread;
                    List<TagDetail> dets = details;
                    KLog.d(TAG, () -> String.format(Locale.US,
                            "event=frame n=%d llIds=%s llFrameMs=%.0f llPipelineMs=%.0f llStaleMs=%d tags=%d used=%s odo=%s turretDeg=%.1f turretMoving=%b frameFix=%s tagDeg=%s dDeg=%s maxSpreadMm=%.0f result=%s upCell=%s tipping=%b",
                            n, rawIds, fMs, pMs, staleMs, observations.size(), idsWith(dets, TagDetail.Status.USED), fmt(odo), tDeg, turretMoving,
                            f.robot == null ? "none" : String.format(Locale.US, "x=%.0f y=%.0f", f.robot.getX(), f.robot.getY()),
                            f.hasHeading() ? String.format(Locale.US, "%.1f", Math.toDegrees(f.headingRad)) : "none",
                            f.hasHeading() ? String.format(Locale.US, "%+.1f", Math.toDegrees(MathFunctions.angleWrapRad(f.headingRad - odo.getTheta()))) : "none",
                            spread, frameVerdict(f, avg, spread, turretMoving), f.upCell, f.tipping));
                    for (TagDetail d : details) {
                        LLResultTypes.FiducialResult rf = raw.get(d.id);
                        KLog.d(TAG, () -> "event=tag n=" + n + " " + rawLog(rf) + " " + tagLog(d, odo, avg));
                    }
                }
            }

            if (kGamePad1.isButtonAFirstPressed()) {
                double fixAgeMs = SharedData.getLimelightFixAgeMs();
                String skip = fixAgeMs > AprilTagConfig.MAX_FIX_AGE_MS
                        ? String.format(Locale.US, "no fresh fix (%s > %.0f ms)", ms(fixAgeMs), AprilTagConfig.MAX_FIX_AGE_MS)
                        : turret.isMoving() ? "turret moving" : null;
                Position before = SharedData.getOdometryWheelIMUPosition();
                double[] off = SharedData.getLimelightOffset().clone();
                double offDeg = Math.toDegrees(SharedData.getLimelightHeadingOffsetRad());
                if (skip == null) logDeltaSummary("final", "before Limelight rezero", stats, headingStats, before);
                new ResetOdometryToLimelight(turret).updateCheckDone();
                Position after = SharedData.getOdometryWheelIMUPosition();
                lastReset = skip != null ? "LIMELIGHT SKIPPED: " + skip
                        : String.format(Locale.US, "LIMELIGHT moved %.0f mm, turned %+.1f deg (tag dDeg %s): %s -> %s",
                        Math.hypot(after.getX() - before.getX(), after.getY() - before.getY()),
                        Math.toDegrees(MathFunctions.angleWrapRad(after.getTheta() - before.getTheta())),
                        Double.isNaN(offDeg) ? "none" : String.format(Locale.US, "%+.1f", offDeg), fmt(before), fmt(after));
                String logged = lastReset;
                KLog.d(TAG, () -> "event=reset " + logged + String.format(Locale.US, " offX=%.0f offY=%.0f", off[0], off[1]));
                if (skip == null) {
                    stats.clear();
                    headingStats = new TagStats();
                }
            }

            // ---- telemetry ----
            Position odo = SharedData.getOdometryWheelIMUPosition();
            double fixAgeMs = SharedData.getLimelightFixAgeMs();
            double[] offset = SharedData.getLimelightOffset();
            telemetry.addLine("dpad: odo ^near corner >far corner <TwoTip v ShootSecond");
            telemetry.addLine("A limelight rezero  LB/RB turret -/+5  X turret 0  B aim  Y clear");
            telemetry.addData("odometry", fmt(odo));
            telemetry.addData("last odo reset", lastReset);
            telemetry.addData("turret", "%.1f deg %s%s, auto-aim %s", turret.getAngleDeg(), turret.isMoving() ? "MOVING" : "still",
                    turret.isClamped() ? " CLAMPED" : "", aiming ? "ON" : "OFF");
            telemetry.addData("limelight", "%s  [%s]", limelightStatus(camera), allianceColor);
            telemetry.addData("limelight rate", "%.1f fps (frame every %.0f ms), pipeline %.0f ms, capture %.0f ms",
                    1000 / llFrameMs, llFrameMs, llPipelineMs, llCaptureMs);
            telemetry.addLine(String.format(Locale.US, "--- this frame (#%d): %d tags, odo heading %.1f, turret %.1f ---",
                    frameCount, details.size(), Math.toDegrees(odoAtFrame.getTheta()), turretDegAtFrame));
            if (frameFix != null && !details.isEmpty()) {
                double[] avg = averageOfUsed(details);
                telemetry.addData("frame result", frameVerdict(frameFix, avg, maxSpread, false));
                telemetry.addData("tag heading", frameFix.hasHeading()
                        ? String.format(Locale.US, "%.1f deg (odo d=%+.1f)", Math.toDegrees(frameFix.headingRad),
                                Math.toDegrees(MathFunctions.angleWrapRad(frameFix.headingRad - odoAtFrame.getTheta())))
                        : "none (needs 2+ used tags; x/y uses odo heading)");
                telemetry.addData("USING", idsWith(details, TagDetail.Status.USED));
                telemetry.addData("rejected (height)", idsWith(details, TagDetail.Status.BETWEEN_BANDS));
                telemetry.addData("ignored (not ours)", idsWith(details, TagDetail.Status.NOT_OURS));
            }
            for (TagDetail d : details) {
                String head = "tag " + d.id + (d.cell == 0 ? "" : " (" + d.cell + ")");
                switch (d.status) {
                    case NOT_OURS:
                        telemetry.addData(head, "NOT OURS, ignored  cam x=%.0f y=%.0f z=%.0f", d.camRightMM, d.camDownMM, d.camOutMM);
                        break;
                    case BETWEEN_BANDS:
                        telemetry.addData(head, "REJECTED height %.0f (up %.0f / down %.0f, tol %.0f)",
                                d.heightMM, d.heightIfUpMM, d.heightIfDownMM, AprilTagConfig.TAG_HEIGHT_TOLERANCE_MM);
                        break;
                    case USED:
                        double dX = d.robotXMM - odoAtFrame.getX(), dY = d.robotYMM - odoAtFrame.getY();
                        double dH = tagHeadingDeltaDeg(d, odoAtFrame);
                        telemetry.addData(head, "ROBOT x=%.0f y=%.0f  delta (%+.0f, %+.0f, %+.1f°) = %s of %.0f mm",
                                d.robotXMM, d.robotYMM, dX, dY, dH, pctOfRange(dX, dY, dH, rangeMm(d)), rangeMm(d));
                        telemetry.addLine("    LL " + rawLog(raw.get(d.id)));
                        telemetry.addLine(String.format(Locale.US, "    cam r=%.0f d=%.0f o=%.0f  h=%.0f %s",
                                d.camRightMM, d.camDownMM, d.camOutMM, d.heightMM, d.looksUp ? "UP" : "DOWN"));
                        telemetry.addLine(String.format(Locale.US, "    inRobot f=%.0f r=%.0f  tagField x=%.0f y=%.0f",
                                d.tagInRobotXMM, d.tagInRobotYMM, d.tagFieldXMM, d.tagFieldYMM));
                        break;
                }
            }

            telemetry.addLine("--- windowed fix (what A applies) ---");
            telemetry.addData("fix", "%s, %s", fixAgeMs <= AprilTagConfig.MAX_FIX_AGE_MS ? "FRESH" : "stale", ms(fixAgeMs));
            telemetry.addData("fix pose", fmt(SharedData.getLimelightGlobalPosition()));
            double offThetaRad = SharedData.getLimelightHeadingOffsetRad();
            telemetry.addData("rezero would move", "x=%+.0f y=%+.0f (%.0f mm) heading %s", offset[0], offset[1],
                    Math.hypot(offset[0], offset[1]), Double.isNaN(offThetaRad) ? "unchanged (no tag heading)"
                            : String.format(Locale.US, "%+.1f deg%s", Math.toDegrees(offThetaRad),
                            !AprilTagConfig.REZERO_HEADING ? " (OFF in config)"
                                    : Math.abs(Math.toDegrees(offThetaRad)) > AprilTagConfig.MAX_HEADING_FIX_DEG ? " (TOO BIG, skipped)" : ""));

            telemetry.addLine("--- AVERAGE since last clear: (dX mm, dY mm, dHeading deg) vs odometry, then % of range ---");
            long nowMs = System.currentTimeMillis();
            for (Map.Entry<Integer, TagStats> e : stats.entrySet()) {
                TagStats s = e.getValue();
                boolean seenNow = raw.containsKey(e.getKey());
                telemetry.addData("  tag " + e.getKey(), "(%+.0f, %+.0f, %+.1f) ±(%.0f, %.0f, %.1f) = %s @%.0f mm n=%d %s",
                        s.meanX(), s.meanY(), s.meanH(), s.sdX(), s.sdY(), s.sdH(),
                        pctOfRange(s.meanX(), s.meanY(), s.meanH(), s.meanR()), s.meanR(), s.n,
                        seenNow ? "SEEN NOW" : String.format(Locale.US, "not seen %.1f s", (nowMs - s.lastSeenMs) / 1000.0));
            }
            if (headingStats.n > 0) {
                telemetry.addData("  all-tags heading", "%+.1f ±%.1f deg n=%d", headingStats.meanH(), headingStats.sdH(), headingStats.n);
            }
            telemetry.update();

            long now = System.currentTimeMillis();
            // Periodic list only while new samples come in: a covered / unseen tag stops producing lines.
            boolean newSamples = false;
            for (TagStats ts : stats.values()) newSamples |= ts.sinceLog > 0;
            if (now - lastStatsLog >= STATS_LOG_MS && newSamples) {
                lastStatsLog = now;
                logDeltaSummary("periodic", "", stats, headingStats, odo);
            }
        }
        logDeltaSummary("final", "stop", stats, headingStats, SharedData.getOdometryWheelIMUPosition());
        camera.stop();
        cleanupRobot();
    }

    /**
     * The per-tag delta list on its own log tag (Vision_TagDelta): a header line, one line per tag, one for heading.
     * reason=final marks the list as it stood at stop or just before it was cleared.
     */
    private static void logDeltaSummary(String reason, String why, Map<Integer, TagStats> stats, TagStats heading, Position odo) {
        if (stats.isEmpty() && heading.n == 0) return;
        KLog.d(DELTA_TAG, () -> "event=summary reason=" + reason + (why.isEmpty() ? "" : " why=\"" + why + "\"")
                + " odo=" + fmt(odo) + " tags=" + stats.size() + " format=(dX mm, dY mm, dHeading deg) +-(sd) pct=(% of range, heading as 100*tan) rangeMm n");
        for (Map.Entry<Integer, TagStats> e : stats.entrySet()) {
            TagStats s = e.getValue();
            int id = e.getKey();
            int fresh = s.sinceLog;
            double agoS = (System.currentTimeMillis() - s.lastSeenMs) / 1000.0;
            KLog.d(DELTA_TAG, () -> String.format(Locale.US,
                    "reason=%s tag %d: (%+.0f, %+.0f, %+.2f) +-(%.0f, %.0f, %.2f) pct=%s rangeMm=%.0f n=%d newSinceLastLine=%d lastSeenSAgo=%.1f",
                    reason, id, s.meanX(), s.meanY(), s.meanH(), s.sdX(), s.sdY(), s.sdH(),
                    pctOfRange(s.meanX(), s.meanY(), s.meanH(), s.meanR()), s.meanR(), s.n, fresh, agoS));
            s.sinceLog = 0;
        }
        if (heading.n > 0) {
            KLog.d(DELTA_TAG, () -> String.format(Locale.US, "reason=%s all-tags heading: %+.2f +-%.2f deg n=%d",
                    reason, heading.meanH(), heading.sdH(), heading.n));
        }
    }

    /** What the Limelight itself reports, before any of our filtering: answers "does it see anything at all?". */
    private static String limelightStatus(LimelightAprilTagCamera camera) {
        LLResult r = camera.getLimelight().getLatestResult();
        if (r == null) return "NO RESULT (not connected / not started)";
        StringBuilder ids = new StringBuilder();
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) ids.append(f.getFiducialId()).append(' ');
        return String.format(Locale.US, "pipe %d, %s, stale %d ms, ids [ %s]", r.getPipelineIndex(),
                r.isValid() ? "valid" : "NO TAGS", r.getStaleness(), ids);
    }

    private static String idsWith(List<TagDetail> details, TagDetail.Status status) {
        StringBuilder sb = new StringBuilder();
        for (TagDetail d : details) if (d.status == status) sb.append(d.id).append(' ');
        return sb.length() == 0 ? "-" : sb.toString().trim();
    }

    /** Average robot x/y of the USED tags, NaN if none. */
    private static double[] averageOfUsed(List<TagDetail> details) {
        double sx = 0, sy = 0;
        int n = 0;
        for (TagDetail d : details) {
            if (d.status != TagDetail.Status.USED) continue;
            sx += d.robotXMM;
            sy += d.robotYMM;
            n++;
        }
        return n == 0 ? new double[]{Double.NaN, Double.NaN} : new double[]{sx / n, sy / n};
    }

    /** Why this frame's position is (not) going into the window. Mirrors HiveStateDetectionAction + AprilTagDetectionAction. */
    private static String frameVerdict(HiveStateDetectionAction.Fix f, double[] avg, double maxSpread, boolean turretMoving) {
        if (f.tagsUsed == 0) return "NO POSITION: no usable tag";
        if (f.robot == null) {
            if (maxSpread > AprilTagConfig.MAX_TAG_SPREAD_MM) {
                return String.format(Locale.US, "DROPPED: tags disagree (%.0f > %.0f mm)", maxSpread, AprilTagConfig.MAX_TAG_SPREAD_MM);
            }
            return String.format(Locale.US, "DROPPED: off field (avg x=%.0f y=%.0f)", avg[0], avg[1]);
        }
        if (turretMoving) return "DROPPED: turret moving";
        return String.format(Locale.US, "OK x=%.0f y=%.0f from %d tags (spread %.0f mm)", f.robot.getX(), f.robot.getY(), f.tagsUsed, maxSpread);
    }

    /** The Limelight's own numbers for one tag: angle off its crosshair and how much of the image the tag fills. */
    private static String rawLog(LLResultTypes.FiducialResult f) {
        if (f == null) return "llRaw=none";
        return String.format(Locale.US, "llTxDeg=%.1f llTyDeg=%.1f llAreaPct=%.3f", f.getTargetXDegrees(), f.getTargetYDegrees(), f.getTargetArea());
    }

    private static String tagLog(TagDetail d, Position odo, double[] avg) {
        return String.format(Locale.US,
                "id=%d cell=%s status=%s camR=%.0f camD=%.0f camO=%.0f heightMm=%.0f upZ=%.0f downZ=%.0f looksUp=%b"
                        + " fwd=%.0f right=%.0f inRobotX=%.0f inRobotY=%.0f tagFieldX=%.0f tagFieldY=%.0f"
                        + " robotX=%.0f robotY=%.0f delta=(%+.0f, %+.0f, %+.2f) deltaPct=%s rangeMm=%.0f dAvgMm=%.0f",
                d.id, d.cell == 0 ? "-" : String.valueOf(d.cell), d.status, d.camRightMM, d.camDownMM, d.camOutMM,
                d.heightMM, d.heightIfUpMM, d.heightIfDownMM, d.looksUp, d.tagForwardMM, d.tagRightMM,
                d.tagInRobotXMM, d.tagInRobotYMM, d.tagFieldXMM, d.tagFieldYMM, d.robotXMM, d.robotYMM,
                d.robotXMM - odo.getX(), d.robotYMM - odo.getY(),
                d.status == TagDetail.Status.USED ? tagHeadingDeltaDeg(d, odo) : Double.NaN,
                d.status == TagDetail.Status.USED
                        ? pctOfRange(d.robotXMM - odo.getX(), d.robotYMM - odo.getY(), tagHeadingDeltaDeg(d, odo), rangeMm(d)) : "-",
                rangeMm(d), Math.hypot(d.robotXMM - avg[0], d.robotYMM - avg[1]));
    }

    private static String ms(double ageMs) {
        return Double.isInfinite(ageMs) ? "never" : String.format(Locale.US, "%.0f ms ago", ageMs);
    }

    private static String fmt(Position p) {
        if (p == null) return "none";
        return String.format(Locale.US, "x=%.0f y=%.0f h=%.1f deg", p.getX(), p.getY(), Math.toDegrees(p.getTheta()));
    }
}
