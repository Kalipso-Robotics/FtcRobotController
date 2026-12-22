package org.firstinspires.ftc.teamcode.kalipsorobotics.test.navigation;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.PoseHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.DriveConstants;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.FollowPathAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.HolonomicDrive;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.PathPoint;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.PathRunCsv;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Locale;

/**
 * PurePursuitTuningRunner for the pursuit package: runs FollowPathAction over the same test paths,
 * logs how each run went, and lets you change DriveConstants between (and during) runs.
 *
 * gamepad1:
 *   dpad up/down     pick the test path
 *   A                run it from where the robot is now (relative to the robot's pose)
 *   B                drive back to where the last run started
 *   X                abort the current run
 *   LB / RB          pick a constant to tune
 *   dpad right/left  that constant x1.1 / x0.9
 *   Y                log every constant's current value
 * Everything in DriveConstants can also be changed on FTC Dashboard. The kPs apply right away.
 * MAX_SPEED, KS, KV and KA apply from the next run, because the path is planned when a run starts.
 * LOOKAHEAD and MAX_ACCEL do some of both.
 * Changes are not saved: copy good values into DriveConstants.java.
 *
 * Every loop is logged to the FollowPathCalibration file and graphed on the dashboard. SPEED should
 * follow PLANNED, apart from the ramp up at the start. Each run ends with one summary line
 * (logcat tag FollowPathCalibration) and one row in RobotLogs/PathRunResults_FollowPath.csv
 * (see PathRunCsv), to compare with PathRunResults_OldPurePursuit.csv from PurePursuitOldVersionRunner on
 * branch old-pure-pursuit-test. Keep the paths the same in both.
 */
@Config
@TeleOp(name = "FollowPathTuningRunner", group = "Tuning")
public class FollowPathTuningRunner extends KOpMode {
    private static final String TAG = "FollowPathCalibration";

    /** Test path length, mm. */
    public static double DISTANCE_MM = 1827;
    /** A run is aborted after this long, ms. */
    public static double RUN_TIMEOUT_MS = 8000;
    /** How long to keep measuring after a run ends, so coasting counts in the final error, ms. */
    public static double COAST_MS = 300;

    private static final String[] PATH_NAMES = {
            "Straight", "Strafe", "Diagonal", "Straight + turn 90", "L", "S curve", "Turn in place 180 and move straight", "Straight and back"
    };

    /** Waypoints relative to the robot at the start of the run: {forward mm, sideways mm toward the robot's +Y side, heading change deg}. */
    private static double[][] pathWaypoints(int index, double d) {
        switch (index) {
            case 0: return new double[][]{{d, 0, 0}};
            case 1: return new double[][]{{0, d, 0}};
            case 2: return new double[][]{{0.7 * d, 0.7 * d, 0}};
            case 3: return new double[][]{{d, 0, 90}};
            case 4: return new double[][]{{d, 0, 0}, {d, 0.5 * d, 0}};
            case 5: return new double[][]{{d / 3, d / 4, 0}, {2 * d / 3, -d / 4, 0}, {d, 0, 0}};
            case 6: return new double[][]{{0, 0, 180}, {d, 0, 180}};
            case 7: return new double[][]{{d, 0, 0}, {0, 0, 0}};
            default: throw new IllegalArgumentException("No waypoints for path " + index);
        }
    }

    // Constants tunable from the gamepad (dashboard can change all of them)
    private static final String[] TUNABLE = {
            "VELOCITY_KP", "POSITION_KP", "HEADING_KP", "LOOKAHEAD_MM", "MAX_SPEED_MM_S", "MAX_ACCEL_MM_S2",
            "KS", "KV", "KA"
    };

    private static double getConstant(int i) {
        switch (i) {
            case 0: return DriveConstants.VELOCITY_KP;
            case 1: return DriveConstants.POSITION_KP;
            case 2: return DriveConstants.HEADING_KP;
            case 3: return DriveConstants.LOOKAHEAD_MM;
            case 4: return DriveConstants.MAX_SPEED_MM_S;
            case 5: return DriveConstants.MAX_ACCEL_MM_S2;
            case 6: return DriveConstants.KS;
            case 7: return DriveConstants.KV;
            default: return DriveConstants.KA;
        }
    }

    private static void setConstant(int i, double value) {
        switch (i) {
            case 0: DriveConstants.VELOCITY_KP = value; break;
            case 1: DriveConstants.POSITION_KP = value; break;
            case 2: DriveConstants.HEADING_KP = value; break;
            case 3: DriveConstants.LOOKAHEAD_MM = value; break;
            case 4: DriveConstants.MAX_SPEED_MM_S = value; break;
            case 5: DriveConstants.MAX_ACCEL_MM_S2 = value; break;
            case 6: DriveConstants.KS = value; break;
            case 7: DriveConstants.KV = value; break;
            default: DriveConstants.KA = value; break;
        }
    }

    private DriveTrain driveTrain;
    private KFileWriter logFile;
    private int pathIndex = 0;
    private int tunableIndex = 0;
    private int runNumber = 0;
    private Pose2d lastRunStart = null;
    private final Deque<String> recentSummaries = new ArrayDeque<>();

    @Override
    protected void initializeRobot() {
        super.initializeRobot();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        DriveTrain.setInstanceNull();
        driveTrain = DriveTrain.getInstance(opModeUtilities);
        IMUModule.setInstanceNull();
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, new Position(0, 0, 0));

        try {
            logFile = new KFileWriter(TAG, opModeUtilities);
            logFile.writeLine("run,path,t_ms,x,y,heading_deg,speed,planned,accel_along,off_path,heading_err_deg,dist_to_end,voltage,"
                    + String.join(",", TUNABLE));
        } catch (RuntimeException e) {
            KLog.e(TAG, "Failed to open log file", e);
            logFile = null;
        }

        // Send the graph variables once now so they can be picked on the dashboard before the first run.
        addGraphData(0, 0, 0, 0, 0);
        telemetry.update();
    }

    /** The numbers graphed on the dashboard. Sent while idle too (as 0), so the graph always lists them. */
    private void addGraphData(double speed, double planned, double offPath, double headingErrorDeg, double distToEnd) {
        telemetry.addData("SPEED", speed);
        telemetry.addData("PLANNED", planned);
        telemetry.addData("offPath", offPath);
        telemetry.addData("headingErrDeg", headingErrorDeg);
        telemetry.addData("distToEnd", distToEnd);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        waitForStart();

        try {
            while (opModeIsActive()) {
                opModeUtilities.clearBulkCache();
                handleMenuButtons();

                if (kGamePad1.isButtonAFirstPressed()) {
                    Pose2d start = pose();
                    lastRunStart = start;
                    runPath(PATH_NAMES[pathIndex], fromRobot(start, pathWaypoints(pathIndex, DISTANCE_MM)));
                } else if (kGamePad1.isButtonBFirstPressed() && lastRunStart != null) {
                    List<Pose2d> back = new ArrayList<>();
                    back.add(pose());
                    back.add(lastRunStart);
                    runPath("Return to start", back);
                }

                showMenu();
                sleep(20);
            }
        } finally {
            driveTrain.setPower(0);
            if (logFile != null) logFile.close();
            cleanupRobot();
        }
    }

    // ============================ One run ============================

    /** The first waypoint is where the robot is now. */
    private void runPath(String name, List<Pose2d> waypoints) {
        runNumber++;
        Pose2d end = waypoints.get(waypoints.size() - 1);
        Pose2d beforeEnd = waypoints.get(waypoints.size() - 2);

        // A fresh drive each run, so it uses KS, KV and KA as they are right now.
        HolonomicDrive drive = HolonomicDrive.forRobot(driveTrain, hardwareMap);
        FollowPathAction move = new FollowPathAction(drive).setTimeoutMs(RUN_TIMEOUT_MS);
        move.setName("tune" + runNumber);
        for (Pose2d p : waypoints) {
            move.addPoint(p.x, p.y, Math.toDegrees(p.heading));
        }
        // The same plan FollowPathAction makes, kept here to compare the robot against.
        Progress progress = new Progress(
                Path.fromWaypoints(waypoints, DriveConstants.feedforward(), DriveConstants.kinematics()));

        // Overshoot = how far the robot goes past the end along the final approach direction.
        double approachX = end.x - beforeEnd.x;
        double approachY = end.y - beforeEnd.y;
        double approachLen = Math.hypot(approachX, approachY);
        boolean hasApproach = approachLen > 1;

        double peakSpeed = 0, maxDecel = 0, maxOffPath = 0, maxHeadingErrorDeg = 0, maxOvershoot = 0;
        double firstWithinToleranceMs = -1;
        double doneMs = -1;
        boolean aborted = false;
        long startNanos = System.nanoTime();

        KLog.d(TAG, () -> String.format(Locale.US, "run %d %s start %s -> end %s, %d legs, %s",
                runNumber, name, waypoints.get(0), end, progress.legs.size(), constantsString()));

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            handleMenuButtons(); // tuning works mid-run too
            double tMs = (System.nanoTime() - startNanos) / 1e6;
            if (doneMs < 0) {
                if (kGamePad1.isButtonXFirstPressed()) {
                    aborted = true;
                    drive.stop();
                    doneMs = tMs;
                } else if (move.updateCheckDone()) {
                    doneMs = tMs;
                }
            } else if (tMs - doneMs > COAST_MS) {
                break;
            }

            Pose2d pose = pose();
            PoseHistory.Motion m = SharedData.getOdometryWheelIMUMotion(80);
            double vx = m == null ? 0 : m.vx * 1000, vy = m == null ? 0 : m.vy * 1000; // mm/s
            double speed = Math.hypot(vx, vy);
            double accelAlong = (m == null || speed < 1) ? 0 : (m.ax * vx + m.ay * vy) / speed * 1e6; // m.ax is mm/ms^2 -> mm/s^2
            double distToEnd = pose.distanceTo(end);
            PathPoint closest = progress.closest(pose);
            double planned = doneMs < 0 ? closest.speed : 0;
            double offPath = pose.distanceTo(closest.pose);
            double headingErrorDeg = Math.toDegrees(MathFunctions.angleWrapRad(closest.pose.heading - pose.heading));

            peakSpeed = Math.max(peakSpeed, speed);
            maxDecel = Math.max(maxDecel, -accelAlong);
            maxOffPath = Math.max(maxOffPath, offPath);
            maxHeadingErrorDeg = Math.max(maxHeadingErrorDeg, Math.abs(headingErrorDeg));
            if (hasApproach) {
                double past = ((pose.x - end.x) * approachX + (pose.y - end.y) * approachY) / approachLen;
                maxOvershoot = Math.max(maxOvershoot, past);
            }
            if (firstWithinToleranceMs < 0 && progress.onLastLeg() && distToEnd < DriveConstants.POSITION_TOLERANCE_MM) {
                firstWithinToleranceMs = tMs;
            }

            if (logFile != null) {
                StringBuilder line = new StringBuilder(String.format(Locale.US,
                        "%d,%s,%.0f,%.1f,%.1f,%.2f,%.0f,%.0f,%.0f,%.1f,%.2f,%.1f,%.2f",
                        runNumber, name, tMs, pose.x, pose.y, Math.toDegrees(pose.heading),
                        speed, planned, accelAlong, offPath, headingErrorDeg, distToEnd, SharedData.getVoltage()));
                for (int i = 0; i < TUNABLE.length; i++) {
                    line.append(String.format(Locale.US, ",%.7g", getConstant(i)));
                }
                logFile.writeLine(line.toString());
            }

            // Dashboard graphs: speed vs planned is the one to watch
            addGraphData(speed, planned, offPath, headingErrorDeg, distToEnd);
            telemetry.addData("Running", "%s (X = abort)", name);
            addTuningLine();
            telemetry.update();
        }
        boolean reached = drive.atGoal();
        drive.stop();
        if (doneMs < 0) { // the OpMode was stopped mid-run
            aborted = true;
            doneMs = (System.nanoTime() - startNanos) / 1e6;
        }

        Pose2d finalPose = pose();
        double finalError = finalPose.distanceTo(end);
        double finalHeadingErrorDeg = Math.toDegrees(MathFunctions.angleWrapRad(end.heading - finalPose.heading));
        String outcome = aborted ? " ABORTED" : reached ? "" : " NOT REACHED";
        String settle = firstWithinToleranceMs < 0 || !reached ? "-"
                : String.format(Locale.US, "%.0f ms", Math.max(0, doneMs - firstWithinToleranceMs));

        String summary = String.format(Locale.US,
                "#%d %s%s: %.0f ms, %d legs, err %.0f mm %.1f deg, overshoot %s, off path %.0f mm, "
                        + "max heading err %.1f deg, peak %.0f mm/s, max decel %.0f mm/s^2, settle %s",
                runNumber, name, outcome, doneMs, progress.legs.size(), finalError, finalHeadingErrorDeg,
                hasApproach ? String.format(Locale.US, "%.0f mm", maxOvershoot) : "-",
                maxOffPath, maxHeadingErrorDeg, peakSpeed, maxDecel, settle);
        KLog.d(TAG, () -> summary + " | " + constantsString());
        if (logFile != null) logFile.writeLine("# " + summary + " | " + constantsString());
        PathRunCsv.append(opModeUtilities, "FollowPath", name, aborted ? "aborted" : reached ? "done" : "not reached",
                doneMs, finalPose.x, finalPose.y, Math.toDegrees(finalPose.heading),
                end.x, end.y, Math.toDegrees(end.heading));
        recentSummaries.addFirst(summary);
        while (recentSummaries.size() > 4) recentSummaries.removeLast();
    }

    /** Finds the planned point the robot is at, moving only forward along the path like PurePursuitController does. */
    private static final class Progress {
        final List<List<PathPoint>> legs;
        private int leg;
        private int index;

        Progress(Path path) {
            legs = path.legs();
        }

        boolean onLastLeg() {
            return leg == legs.size() - 1;
        }

        PathPoint closest(Pose2d pose) {
            Pose2d legEnd = legs.get(leg).get(legs.get(leg).size() - 1).pose;
            advance(pose);
            if (!onLastLeg() && index == legs.get(leg).size() - 1
                    && pose.distanceTo(legEnd) < DriveConstants.POSITION_TOLERANCE_MM
                    && Math.abs(MathFunctions.angleWrapRad(legEnd.heading - pose.heading))
                    < Math.toRadians(DriveConstants.HEADING_TOLERANCE_DEG)) {
                leg++;
                index = 0;
                advance(pose);
            }
            return legs.get(leg).get(index);
        }

        private void advance(Pose2d pose) {
            List<PathPoint> points = legs.get(leg);
            while (index + 1 < points.size()
                    && pose.distanceTo(points.get(index + 1).pose) <= pose.distanceTo(points.get(index).pose)) {
                index++;
            }
        }
    }

    // ============================ Menu + tuning ============================

    private void handleMenuButtons() {
        if (kGamePad1.isDpadUpFirstPressed()) {
            pathIndex = (pathIndex + PATH_NAMES.length - 1) % PATH_NAMES.length;
        } else if (kGamePad1.isDpadDownFirstPressed()) {
            pathIndex = (pathIndex + 1) % PATH_NAMES.length;
        }
        if (kGamePad1.isRightBumperFirstPressed()) {
            tunableIndex = (tunableIndex + 1) % TUNABLE.length;
        } else if (kGamePad1.isLeftBumperFirstPressed()) {
            tunableIndex = (tunableIndex + TUNABLE.length - 1) % TUNABLE.length;
        }
        if (kGamePad1.isDpadRightFirstPressed()) {
            changeConstant(1.1);
        } else if (kGamePad1.isDpadLeftFirstPressed()) {
            changeConstant(0.9);
        }
        if (kGamePad1.isButtonYFirstPressed()) {
            KLog.d(TAG, () -> "constants: " + constantsString());
        }
    }

    private void changeConstant(double factor) {
        double before = getConstant(tunableIndex);
        setConstant(tunableIndex, before * factor);
        double after = getConstant(tunableIndex);
        KLog.d(TAG, () -> String.format(Locale.US, "%s %.7g -> %.7g", TUNABLE[tunableIndex], before, after));
    }

    private void showMenu() {
        addGraphData(0, 0, 0, 0, 0);
        telemetry.addData("Path (dpad up/down)", "%d: %s, %.0f mm", pathIndex, PATH_NAMES[pathIndex], DISTANCE_MM);
        telemetry.addLine("A run   B back to last start   X abort   Y log constants");
        telemetry.addData("Pose", pose().toString());
        addTuningLine();
        for (String s : recentSummaries) {
            telemetry.addLine(s);
        }
        telemetry.update();
    }

    private void addTuningLine() {
        telemetry.addData("Tune (LB/RB, dpad L/R)", "%s = %.7g", TUNABLE[tunableIndex], getConstant(tunableIndex));
    }

    private static String constantsString() {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < TUNABLE.length; i++) {
            if (i > 0) sb.append(", ");
            sb.append(TUNABLE[i]).append('=').append(String.format(Locale.US, "%.7g", getConstant(i)));
        }
        return sb.toString();
    }

    private static Pose2d pose() {
        return Pose2d.of(SharedData.getOdometryWheelIMUPosition());
    }

    /** The start pose, then the {forward, sideways (+Y), heading change deg} offsets from it as field poses. */
    private static List<Pose2d> fromRobot(Pose2d start, double[][] offsets) {
        double c = Math.cos(start.heading), s = Math.sin(start.heading);
        List<Pose2d> out = new ArrayList<>();
        out.add(start);
        for (double[] offset : offsets) {
            out.add(new Pose2d(
                    start.x + offset[0] * c - offset[1] * s,
                    start.y + offset[0] * s + offset[1] * c,
                    MathFunctions.angleWrapRad(start.heading + Math.toRadians(offset[2]))));
        }
        return out;
    }
}
