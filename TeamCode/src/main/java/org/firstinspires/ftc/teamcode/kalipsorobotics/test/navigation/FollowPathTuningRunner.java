package org.firstinspires.ftc.teamcode.kalipsorobotics.test.navigation;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.DriveConstants;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.FollowPathAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.KalipsoFollower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.KalipsoFrame;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.Follower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.FollowerConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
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
 * Everything in DriveConstants.FOLLOWER can also be changed on FTC Dashboard, in inches. This
 * runner shows and logs mm. The kPs apply right away. MAX_SPEED applies from the next run, because
 * the path's speeds are planned when a run starts. The others do some of both.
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
    private static final double MM_PER_INCH = KalipsoFrame.MM_PER_INCH;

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

    /** In volts, mm, s and rad, as the names say. FOLLOWER holds the same constants in inches. */
    private static double getConstant(int i) {
        FollowerConfig c = DriveConstants.FOLLOWER;
        switch (i) {
            case 0: return c.velocityKp / MM_PER_INCH;
            case 1: return c.positionKp;
            case 2: return c.headingKp;
            case 3: return c.lookahead * MM_PER_INCH;
            case 4: return c.maxSpeed * MM_PER_INCH;
            case 5: return c.maxAccel * MM_PER_INCH;
            case 6: return c.kS;
            case 7: return c.kV / MM_PER_INCH;
            default: return c.kA / MM_PER_INCH;
        }
    }

    private static void setConstant(int i, double value) {
        FollowerConfig c = DriveConstants.FOLLOWER;
        switch (i) {
            case 0: c.velocityKp = value * MM_PER_INCH; break;
            case 1: c.positionKp = value; break;
            case 2: c.headingKp = value; break;
            case 3: c.lookahead = value / MM_PER_INCH; break;
            case 4: c.maxSpeed = value / MM_PER_INCH; break;
            case 5: c.maxAccel = value / MM_PER_INCH; break;
            case 6: c.kS = value; break;
            case 7: c.kV = value * MM_PER_INCH; break;
            default: c.kA = value * MM_PER_INCH; break;
        }
    }

    private DriveTrain driveTrain;
    private KFileWriter logFile;
    private int pathIndex = 0;
    private int tunableIndex = 0;
    private int runNumber = 0;
    private Position lastRunStart = null;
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
                    Position start = pose();
                    lastRunStart = start;
                    runPath(PATH_NAMES[pathIndex], fromRobot(start, pathWaypoints(pathIndex, DISTANCE_MM)));
                } else if (kGamePad1.isButtonBFirstPressed() && lastRunStart != null) {
                    List<Position> back = new ArrayList<>();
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
    private void runPath(String name, List<Position> waypoints) {
        runNumber++;
        Position end = waypoints.get(waypoints.size() - 1);
        Position beforeEnd = waypoints.get(waypoints.size() - 2);

        Path path = path(waypoints);
        long legs = path.segments().stream().filter(segment -> segment.fromRest).count();
        double lastLegLength = 0;
        for (Path.Segment segment : path.segments()) {
            if (segment.fromRest) {
                lastLegLength = 0;
            }
            for (int i = 1; i < segment.poses.size(); i++) {
                lastLegLength += segment.poses.get(i - 1).distanceTo(segment.poses.get(i));
            }
        }
        Follower follower = KalipsoFollower.create(hardwareMap);
        FollowPathAction move = new FollowPathAction(follower).setPath(robot -> path).setTimeoutMs(RUN_TIMEOUT_MS);
        move.setName("tune" + runNumber);

        // Overshoot = how far the robot goes past the end along the final approach direction.
        double approachX = end.getX() - beforeEnd.getX();
        double approachY = end.getY() - beforeEnd.getY();
        double approachLen = Math.hypot(approachX, approachY);
        boolean hasApproach = approachLen > 1;

        double peakSpeed = 0, maxDecel = 0, maxOffPath = 0, maxHeadingErrorDeg = 0, maxOvershoot = 0;
        double firstWithinToleranceMs = -1;
        double doneMs = -1;
        boolean aborted = false;
        long startNanos = System.nanoTime();

        KLog.d(TAG, () -> String.format(Locale.US, "run %d %s start %s -> end %s, %d legs, %s", runNumber, name,
                KalipsoFollower.describe(waypoints.get(0)), KalipsoFollower.describe(end), legs, constantsString()));

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            handleMenuButtons(); // tuning works mid-run too
            double tMs = (System.nanoTime() - startNanos) / 1e6;
            if (doneMs < 0) {
                if (kGamePad1.isButtonXFirstPressed()) {
                    aborted = true;
                    follower.stop();
                    doneMs = tMs;
                } else if (move.updateCheckDone()) {
                    doneMs = tMs;
                }
            } else if (tMs - doneMs > COAST_MS) {
                break;
            } else {
                follower.periodic(); // keeps crossTrackError() up to date while the robot coasts
            }

            Position pose = pose();
            PositionHistory.Motion m = SharedData.getOdometryWheelIMUMotion(80);
            double vx = m == null ? 0 : m.vx * 1000, vy = m == null ? 0 : m.vy * 1000; // mm/s
            double speed = Math.hypot(vx, vy);
            double accelAlong = (m == null || speed < 1) ? 0 : (m.ax * vx + m.ay * vy) / speed * 1e6; // m.ax is mm/ms^2 -> mm/s^2
            double distToEnd = pose.distanceTo(end);
            Position closest = KalipsoFrame.toKalipso(follower.closestPose());
            double planned = doneMs < 0 ? follower.plannedSpeed() * MM_PER_INCH : 0;
            // The closest pose stays where the run ended, so while coasting only the sideways distance counts.
            double offPath = doneMs < 0 ? pose.distanceTo(closest) : Math.abs(follower.crossTrackError()) * MM_PER_INCH;
            double headingErrorDeg = Math.toDegrees(MathFunctions.angleWrapRad(closest.getTheta() - pose.getTheta()));

            peakSpeed = Math.max(peakSpeed, speed);
            maxDecel = Math.max(maxDecel, -accelAlong);
            maxOffPath = Math.max(maxOffPath, offPath);
            maxHeadingErrorDeg = Math.max(maxHeadingErrorDeg, Math.abs(headingErrorDeg));
            if (hasApproach) {
                double past = ((pose.getX() - end.getX()) * approachX + (pose.getY() - end.getY()) * approachY) / approachLen;
                maxOvershoot = Math.max(maxOvershoot, past);
            }
            boolean onLastLeg = follower.distanceRemaining() < lastLegLength + 0.01;
            if (firstWithinToleranceMs < 0 && onLastLeg
                    && distToEnd < DriveConstants.FOLLOWER.positionTolerance * MM_PER_INCH) {
                firstWithinToleranceMs = tMs;
            }

            if (logFile != null) {
                StringBuilder line = new StringBuilder(String.format(Locale.US,
                        "%d,%s,%.0f,%.1f,%.1f,%.2f,%.0f,%.0f,%.0f,%.1f,%.2f,%.1f,%.2f",
                        runNumber, name, tMs, pose.getX(), pose.getY(), Math.toDegrees(pose.getTheta()),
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
        boolean reached = move.arrived();
        follower.stop();
        if (doneMs < 0) { // the OpMode was stopped mid-run
            aborted = true;
            doneMs = (System.nanoTime() - startNanos) / 1e6;
        }

        Position finalPose = pose();
        double finalError = finalPose.distanceTo(end);
        double finalHeadingErrorDeg = Math.toDegrees(MathFunctions.angleWrapRad(end.getTheta() - finalPose.getTheta()));
        String outcome = aborted ? " ABORTED" : reached ? "" : " NOT REACHED";
        String settle = firstWithinToleranceMs < 0 || !reached ? "-"
                : String.format(Locale.US, "%.0f ms", Math.max(0, doneMs - firstWithinToleranceMs));

        String summary = String.format(Locale.US,
                "#%d %s%s: %.0f ms, %d legs, err %.0f mm %.1f deg, overshoot %s, off path %.0f mm, "
                        + "max heading err %.1f deg, peak %.0f mm/s, max decel %.0f mm/s^2, settle %s",
                runNumber, name, outcome, doneMs, legs, finalError, finalHeadingErrorDeg,
                hasApproach ? String.format(Locale.US, "%.0f mm", maxOvershoot) : "-",
                maxOffPath, maxHeadingErrorDeg, peakSpeed, maxDecel, settle);
        KLog.d(TAG, () -> summary + " | " + constantsString());
        if (logFile != null) logFile.writeLine("# " + summary + " | " + constantsString());
        PathRunCsv.append(opModeUtilities, "FollowPath", name, aborted ? "aborted" : reached ? "done" : "not reached",
                doneMs, finalPose.getX(), finalPose.getY(), Math.toDegrees(finalPose.getTheta()),
                end.getX(), end.getY(), Math.toDegrees(end.getTheta()));
        recentSummaries.addFirst(summary);
        while (recentSummaries.size() > 4) recentSummaries.removeLast();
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
        telemetry.addData("Pose", KalipsoFollower.describe(pose()));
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

    private static Position pose() {
        return SharedData.getOdometryWheelIMUPosition();
    }

    /** The same path FollowPathAction makes from these points. */
    private static Path path(List<Position> waypoints) {
        List<Pose2d> poses = new ArrayList<>();
        for (Position waypoint : waypoints) {
            poses.add(KalipsoFrame.toPedro(waypoint));
        }
        Pose2d[] next = poses.subList(1, poses.size()).toArray(new Pose2d[0]);
        return Path.from(poses.get(0)).waypoints(DriveConstants.FOLLOWER.lookahead, next);
    }

    /** The start pose, then the {forward, sideways (+Y), heading change deg} offsets from it as field poses. */
    private static List<Position> fromRobot(Position start, double[][] offsets) {
        double c = Math.cos(start.getTheta()), s = Math.sin(start.getTheta());
        List<Position> out = new ArrayList<>();
        out.add(start);
        for (double[] offset : offsets) {
            out.add(new Position(
                    start.getX() + offset[0] * c - offset[1] * s,
                    start.getY() + offset[0] * s + offset[1] * c,
                    MathFunctions.angleWrapRad(start.getTheta() + Math.toRadians(offset[2]))));
        }
        return out;
    }
}
