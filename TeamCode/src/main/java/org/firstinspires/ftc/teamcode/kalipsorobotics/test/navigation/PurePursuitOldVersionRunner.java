package org.firstinspires.ftc.teamcode.kalipsorobotics.test.navigation;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.Odometry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.PoseHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.AdaptivePurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.PathRunCsv;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.Locale;
import java.util.Optional;

/**
 * FollowPathTuningRunner's (master) test paths, run on the AdaptivePurePursuitAction from before the
 * pure pursuit changes (commit 7622d222), to compare old vs new. Keep the paths the same in both.
 * No constant tuning here: the old action's constants are private finals inside it.
 *
 * gamepad1:
 *   dpad up/down     pick the test path (PATHS below)
 *   A                run it from where the robot is now (relative to the robot's pose)
 *   B                drive back to where the last run started
 *   X                abort the current run
 * DISTANCE_MM and RUN_TIMEOUT_MS can be changed on FTC Dashboard.
 *
 * Every loop is logged to the PPOldRunner file and graphed on the dashboard (speed vs planned speed
 * vs the stop cap sqrt(2 * STOPPING_ACCEL * distance left)). Each run ends with one summary line
 * (logcat tag PPOldRunner) and one row in RobotLogs/PathRunResults_OldPurePursuit.csv (see
 * PathRunCsv), to compare with FollowPathTuningRunner's PathRunResults_FollowPath.csv.
 * Run times include planning the path, like FollowPathTuningRunner's.
 */
@Config
@TeleOp(name = "PurePursuitOldVersionRunner", group = "Test")
public class PurePursuitOldVersionRunner extends KOpMode {

    private static final String TAG = "PPOldRunner";

    /** Test path length, mm. */
    public static double DISTANCE_MM = 1827;
    /** A run is aborted after this long, ms. */
    public static double RUN_TIMEOUT_MS = 8000;
    /** How long to keep measuring after a run ends, so coasting counts in the final error, ms. Same as FollowPathTuningRunner. */
    public static double COAST_MS = 300;

    /** Waypoints relative to the robot at the start of the run: {forward mm, sideways mm toward the robot's +Y side, heading change deg}. */
    private static final String[] PATH_NAMES = {
            "Straight", "Strafe", "Diagonal", "Straight + turn 90", "L", "S curve", "Turn in place 180 and move straight", "Straight and back"
    };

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

    // Copies of the old AdaptivePurePursuitAction's private constants, only for the stats below
    // (they don't change how the robot drives). Old MAX_ACCELERATION_FINAL = 4500 / 2.
    private static final double STOPPING_ACCEL = 2250;
    /** Same "reached the end" distance PurePursuitTuningRunner uses for settle time (50 mm in PurePursuitConfig). */
    private static final double FINAL_POSITION_TOLERANCE_MM = 50;

    private DriveTrain driveTrain;
    private KFileWriter logFile;
    private int pathIndex = 0;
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
        Odometry.setInstanceNull();
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, new Position(0, 0, 0));

        try {
            logFile = new KFileWriter(TAG, opModeUtilities);
            logFile.writeLine("run,path,t_ms,x,y,theta_deg,speed,planned,stop_cap,accel_along,dist_to_end,voltage");
        } catch (RuntimeException e) {
            KLog.e(TAG, "Failed to open log file", e);
            logFile = null;
        }

        // Send the graph variables once now so they can be picked on the dashboard before the first run.
        addGraphData(0, 0, 0, 0, 0);
        telemetry.update();
    }

    /** The numbers graphed on the dashboard. Sent while idle too (as 0), so the graph always lists them. */
    private void addGraphData(double speed, double planned, double stopCap, double decel, double distToEnd) {
        telemetry.addData("SPEED", speed);
        telemetry.addData("PLANNED", planned);
        telemetry.addData("stopCap", stopCap);
        telemetry.addData("decel", decel);
        telemetry.addData("stoppingAccel", STOPPING_ACCEL);
        telemetry.addData("distToEnd", distToEnd);
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        waitForStartPrecomputingPaths();

        try {
            while (opModeIsActive()) {
                opModeUtilities.clearBulkCache();
                handleMenuButtons();

                if (kGamePad1.isButtonAFirstPressed()) {
                    Position start = SharedData.getOdometryWheelIMUPosition();
                    lastRunStart = start;
                    runPath(PATH_NAMES[pathIndex], start, relativeToRobot(start, pathWaypoints(pathIndex, DISTANCE_MM)));
                } else if (kGamePad1.isButtonBFirstPressed() && lastRunStart != null) {
                    runPath("Return to start", SharedData.getOdometryWheelIMUPosition(), new Position[]{lastRunStart});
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

    private void runPath(String name, Position start, Position[] waypoints) throws InterruptedException {
        runNumber++;
        Position end = waypoints[waypoints.length - 1];
        Position beforeEnd = waypoints.length > 1 ? waypoints[waypoints.length - 2] : start;

        // Fresh action each run.
        AdaptivePurePursuitAction.clearInstanceRegistry();
        AdaptivePurePursuitAction move = new AdaptivePurePursuitAction(driveTrain);
        move.setName("tune" + runNumber);
        move.setMaxTimeOutMS(RUN_TIMEOUT_MS);
        // Plan from the exact pose the waypoints were made from, not a slightly newer reading.
        move.setPlanStartPosition(start);
        for (Position p : waypoints) {
            move.addPosition(p);
        }
        long startNanos = System.nanoTime(); // before planning, so the run time includes it
        while (opModeIsActive() && !move.isPrecomputeDone()) {
            AdaptivePurePursuitAction.runPrecomputeStepForAll();
        }
        double planningMs = (System.nanoTime() - startNanos) / 1e6;
        double estimatedMs = move.getEstimatedPathTimeMS();

        // Overshoot = how far the robot goes past the end along the final approach direction.
        double approachX = end.getX() - beforeEnd.getX();
        double approachY = end.getY() - beforeEnd.getY();
        double approachLen = Math.hypot(approachX, approachY);
        boolean hasApproach = approachLen > 1;

        double peakSpeed = 0, maxDecel = 0, maxLagOverStopCap = 0, maxOvershoot = 0;
        double firstWithinToleranceMs = -1;
        double doneMs = -1;
        boolean aborted = false;

        KLog.d(TAG, () -> String.format(Locale.US, "run %d %s start %s -> end %s, est %.0f ms",
                runNumber, name, start.toCompactString(), end.toCompactString(), estimatedMs));

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            double tMs = (System.nanoTime() - startNanos) / 1e6;
            if (doneMs < 0) {
                if (kGamePad1.isButtonXFirstPressed()) {
                    aborted = true;
                    move.setIsDone(true); // also stops the motors
                    doneMs = tMs;
                } else if (move.updateCheckDone()) {
                    doneMs = tMs;
                }
            } else if (tMs - doneMs > COAST_MS) {
                break;
            }

            Position pose = SharedData.getOdometryWheelIMUPosition();
            PoseHistory.Motion m = SharedData.getOdometryWheelIMUMotion(80);
            double vx = m == null ? 0 : m.vx * 1000, vy = m == null ? 0 : m.vy * 1000; // mm/s
            double speed = Math.hypot(vx, vy);
            double accelAlong = (m == null || speed < 1) ? 0 : (m.ax * vx + m.ay * vy) / speed * 1e6; // m.ax is mm/ms^2 -> mm/s^2
            double distToEnd = pose.distanceTo(end);
            Optional<Position> closest = move.getClosestPathPoint();
            // Distance left along the path too: "Straight and back" starts right on top of its end.
            double pathLeft = closest.isPresent()
                    ? move.getPath().getLastPoint().getDistanceAlongPath() - closest.get().getDistanceAlongPath() : 0;
            double stopCap = Math.sqrt(2 * STOPPING_ACCEL * Math.max(distToEnd, pathLeft));
            double planned = closest.isPresent() && doneMs < 0 ? Math.min(closest.get().getVelocity(), stopCap) : 0;

            peakSpeed = Math.max(peakSpeed, speed);
            maxDecel = Math.max(maxDecel, -accelAlong);
            if (speed > stopCap) maxLagOverStopCap = Math.max(maxLagOverStopCap, speed - stopCap);
            if (hasApproach) {
                double past = ((pose.getX() - end.getX()) * approachX + (pose.getY() - end.getY()) * approachY) / approachLen;
                maxOvershoot = Math.max(maxOvershoot, past);
            }
            if (firstWithinToleranceMs < 0 && distToEnd < FINAL_POSITION_TOLERANCE_MM
                    && pathLeft < 2 * FINAL_POSITION_TOLERANCE_MM) {
                firstWithinToleranceMs = tMs;
            }

            SharedData.refreshVoltage(hardwareMap);
            if (logFile != null) {
                logFile.writeLine(String.format(Locale.US, "%d,%s,%.0f,%.1f,%.1f,%.2f,%.0f,%.0f,%.0f,%.0f,%.1f,%.2f",
                        runNumber, name, tMs, pose.getX(), pose.getY(), Math.toDegrees(pose.getTheta()),
                        speed, planned, stopCap, accelAlong, distToEnd, SharedData.getVoltage()));
            }

            // Dashboard graphs: speed vs planned vs stop cap is the one to watch
            addGraphData(speed, planned, stopCap, -accelAlong, distToEnd);
            telemetry.addData("Running", "%s (X = abort)", name);
            telemetry.update();
        }
        driveTrain.setPower(0);
        if (doneMs < 0) { // the OpMode was stopped mid-run
            aborted = true;
            doneMs = (System.nanoTime() - startNanos) / 1e6;
        }
        // The action doesn't say whether it finished or timed out, so go by the time. Its timeout starts after planning.
        boolean timedOut = !aborted && doneMs - planningMs > RUN_TIMEOUT_MS - 100;

        Position finalPose = SharedData.getOdometryWheelIMUPosition();
        double finalError = finalPose.distanceTo(end);
        double headingErrorDeg = Math.toDegrees(MathFunctions.angleWrapRad(end.getTheta() - finalPose.getTheta()));
        double settleMs = firstWithinToleranceMs < 0 ? Double.NaN : Math.max(0, doneMs - firstWithinToleranceMs);

        String summary = String.format(Locale.US,
                "#%d %s%s: %.0f ms (planning %.0f, est drive %.0f), err %.0f mm %.1f deg, overshoot %s, peak %.0f mm/s, "
                        + "max decel %.0f mm/s^2 (asked %.0f), max over stop cap %.0f mm/s, settle %s",
                runNumber, name, aborted ? " ABORTED" : timedOut ? " NOT REACHED" : "", doneMs, planningMs, estimatedMs, finalError, headingErrorDeg,
                hasApproach ? String.format(Locale.US, "%.0f mm", maxOvershoot) : "-",
                peakSpeed, maxDecel, STOPPING_ACCEL, maxLagOverStopCap,
                Double.isNaN(settleMs) ? "-" : String.format(Locale.US, "%.0f ms", settleMs));
        KLog.d(TAG, () -> summary);
        if (logFile != null) logFile.writeLine("# " + summary);
        PathRunCsv.append(opModeUtilities, "OldPurePursuit", name, aborted ? "aborted" : timedOut ? "not reached" : "done",
                doneMs, finalPose.getX(), finalPose.getY(), Math.toDegrees(finalPose.getTheta()),
                end.getX(), end.getY(), Math.toDegrees(end.getTheta()));
        recentSummaries.addFirst(summary);
        while (recentSummaries.size() > 4) recentSummaries.removeLast();
    }

    // ============================ Menu ============================

    private void handleMenuButtons() {
        if (kGamePad1.isDpadUpFirstPressed()) {
            pathIndex = (pathIndex + PATH_NAMES.length - 1) % PATH_NAMES.length;
        } else if (kGamePad1.isDpadDownFirstPressed()) {
            pathIndex = (pathIndex + 1) % PATH_NAMES.length;
        }
    }

    private void showMenu() {
        addGraphData(0, 0, 0, 0, 0);
        telemetry.addData("Path (dpad up/down)", "%d: %s, %.0f mm", pathIndex, PATH_NAMES[pathIndex], DISTANCE_MM);
        telemetry.addLine("A run   B back to last start   X abort");
        telemetry.addData("Pose", SharedData.getOdometryWheelIMUPosition().toCompactString());
        for (String s : recentSummaries) {
            telemetry.addLine(s);
        }
        telemetry.update();
    }

    /** Turns {forward, sideways (+Y), heading change deg} offsets into field waypoints from the robot's pose. */
    private static Position[] relativeToRobot(Position start, double[][] offsets) {
        double c = Math.cos(start.getTheta()), s = Math.sin(start.getTheta());
        Position[] out = new Position[offsets.length];
        for (int i = 0; i < offsets.length; i++) {
            double fwd = offsets[i][0], side = offsets[i][1];
            // The old planner drops a first waypoint that is exactly on the robot, so a turn in place became
            // a turn while driving. This far off (1e-6 to 3e-5 mm) it keeps it and stops there to turn.
            // It makes the "est" time in the summary too long for that path; the driving is not affected.
            if (i == 0 && fwd == 0 && side == 0) fwd = 1e-5;
            out[i] = new Position(
                    start.getX() + fwd * c - side * s,
                    start.getY() + fwd * s + side * c,
                    MathFunctions.angleWrapRad(start.getTheta() + Math.toRadians(offsets[i][2])));
        }
        return out;
    }
}

