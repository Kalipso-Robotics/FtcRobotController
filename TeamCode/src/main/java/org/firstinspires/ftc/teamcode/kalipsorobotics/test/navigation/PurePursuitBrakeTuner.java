package org.firstinspires.ftc.teamcode.kalipsorobotics.test.navigation;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.Odometry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.AdaptivePurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.PurePursuitConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Closed-loop tuner for the pure pursuit finish: drives a fixed path out and back, grades each run with
 * BrakeRunMetrics, and lets X flip PurePursuitConfig.USE_VECTOR_BRAKING so old and new braking run back to back
 * on the same carpet. Tune K_P, K_P_POS, STOPPING_ACCEL_FRACTION, K_D_HEADING and LATERAL_ACCEL live on the
 * dashboard; a new AdaptivePurePursuitAction is built for every run, so edits apply to the next run.
 * Pattern sources: test/AdaptivePurePursuitTest.java (path build, odometry start, error tracking) and
 * calibration/OdometryPathTest.java (supervised out-and-back with a per-loop trace CSV).
 *
 * Controls: dpad up/down picks the path (forward 1200 mm, strafe 1200 mm, diagonal, 150 mm hop, L corner),
 * A drives it out, Y drives it back to the start, X toggles USE_VECTOR_BRAKING, B aborts the run and zeroes the motors.
 * USE_VECTOR_BRAKING goes back to its value at OpMode start when this OpMode ends, so a toggle here never leaks into
 * an auto. To turn the new braking on for autos, change the default in PurePursuitConfig.
 * Paths are relative to the pose at OpMode start, in that pose's heading (forward = start heading; strafe is the
 * planner's robot-frame +y, i.e. field direction (-sin h, cos h)). The heading is held.
 *
 * SUPERVISED: the robot drives itself. Keep the OpMode stop button and gamepad B in reach. Clear floor needed
 * from the start pose: forward 1.5 m, strafe 1.5 m sideways, diagonal 1.2 m forward and 1.2 m sideways,
 * hop 0.3 m, L corner 1.0 m forward and 1.0 m sideways. Sideways is the follower's +y, which DriveAction's wheel
 * mix drives to the robot's right; that side is not confirmed on the robot, so clear both sides for the first run.
 * Add margin for overshoot while tuning.
 * CSV (RobotLogs): PurePursuitBrakeTrace_* one row per loop while driving, PurePursuitBrakeSummary_* one row per run.
 */
@TeleOp(name = "PurePursuitBrakeTuner", group = "Test")
public class PurePursuitBrakeTuner extends KOpMode {

    private static final String LOG_TAG = "PurePursuitBrakeTuner";

    /** A run still going after this is stopped and graded as TIMEOUT. */
    private static final double RUN_TIMEOUT_MS = 8000;
    private static final double PLAN_TIMEOUT_MS = 3000;
    /** Keeps sampling after the follower reports done, so coasting past the target is still graded. */
    private static final double TAIL_MS = 600;

    private static final String TRACE_HEADER = "t_s,run,path,dir,flag,x_mm,y_mm,hdg_deg,speed_mm_s,peak_cross_track_mm,"
            + "dist_to_target_mm,p_fl,p_fr,p_bl,p_br";
    private static final String SUMMARY_HEADER = "run,path,dir,flag,outcome,elapsed_s,estimated_s,"
            + BrakeRunMetrics.Result.CSV_HEADER + ",K_P,K_P_POS,STOPPING_ACCEL_FRACTION,K_D_HEADING,LATERAL_ACCEL";

    private enum Route {
        FORWARD("forward 1200", new double[][]{{1200, 0}}),
        STRAFE("strafe 1200", new double[][]{{0, 1200}}),
        DIAGONAL("diagonal 850/850", new double[][]{{850, 850}}),
        HOP("hop 150", new double[][]{{150, 0}}),
        L_CORNER("L corner 800+800", new double[][]{{800, 0}, {800, 800}});

        final String label;
        /** Robot-frame offsets (forward, the follower's +y) from the start pose, one per waypoint after the start. */
        final double[][] offsets;

        Route(String label, double[][] offsets) {
            this.label = label;
            this.offsets = offsets;
        }
    }

    private enum Phase { IDLE, PLANNING, DRIVING, TAIL }

    private DriveTrain driveTrain;
    private KFileWriter trace;
    private KFileWriter summary;

    private Position origin;
    private Route route = Route.FORWARD;
    private Phase phase = Phase.IDLE;
    private int runCount = 0;

    private AdaptivePurePursuitAction action;
    private BrakeRunMetrics metrics;
    private List<Position> waypoints;
    private boolean runningBack;
    private String outcome = "";
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime clock = new ElapsedTime();
    private double driveStartS;
    private double estimatedMs;
    private double elapsedS;
    private double lastElapsedS;
    private BrakeRunMetrics.Result lastResult;
    private String lastLine = "no run yet";
    private String notice = "";

    @Override
    protected void initializeRobot() {
        super.initializeRobot();

        DriveTrain.setInstanceNull();
        driveTrain = DriveTrain.getInstance(opModeUtilities);

        IMUModule.setInstanceNull();
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);

        Odometry.setInstanceNull();
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, new Position(0, 0, 0));
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        // X flips a static that outlives this OpMode, and every auto reads it, so put it back on the way out.
        boolean flagAtStart = PurePursuitConfig.USE_VECTOR_BRAKING;
        try {
            trace = new KFileWriter("PurePursuitBrakeTrace", opModeUtilities);
            trace.writeLine(TRACE_HEADER);
            summary = new KFileWriter("PurePursuitBrakeSummary", opModeUtilities);
            summary.writeLine(SUMMARY_HEADER);

            waitForStartPrecomputingPaths();
            if (isStopRequested()) {
                return;
            }
            origin = SharedData.getOdometryWheelIMUPosition();
            clock.reset();

            while (opModeIsActive()) {
                SharedData.refreshVoltage(opModeUtilities.getHardwareMap());
                handleOperator();
                if (phase != Phase.IDLE) {
                    stepRun();
                }
                showTelemetry();
            }
        } finally {
            if (action != null) {
                action.setIsDone(true);
            }
            driveTrain.setPower(0);
            PurePursuitConfig.USE_VECTOR_BRAKING = flagAtStart;
            if (trace != null) trace.close();
            if (summary != null) summary.close();
            cleanupRobot();
        }
    }

    private void handleOperator() {
        boolean up = kGamePad1.isDpadUpFirstPressed();
        boolean down = kGamePad1.isDpadDownFirstPressed();
        boolean a = kGamePad1.isButtonAFirstPressed();
        boolean y = kGamePad1.isButtonYFirstPressed();
        boolean x = kGamePad1.isButtonXFirstPressed();
        if (phase != Phase.IDLE) {
            return;
        }
        Route[] routes = Route.values();
        if (up) route = routes[(route.ordinal() + 1) % routes.length];
        if (down) route = routes[(route.ordinal() + routes.length - 1) % routes.length];
        if (x) PurePursuitConfig.USE_VECTOR_BRAKING = !PurePursuitConfig.USE_VECTOR_BRAKING;
        if (a) startRun(false);
        else if (y) startRun(true);
    }

    private void startRun(boolean back) {
        Position here = SharedData.getOdometryWheelIMUPosition();
        double h = origin.getTheta();
        double cos = Math.cos(h), sin = Math.sin(h);

        List<Position> points = new ArrayList<>();
        points.add(new Position(origin.getX(), origin.getY(), h));
        for (double[] o : route.offsets) {
            points.add(new Position(origin.getX() + cos * o[0] - sin * o[1], origin.getY() + sin * o[0] + cos * o[1], h));
        }
        if (back) {
            Collections.reverse(points);
        }
        if (here.distanceTo(points.get(points.size() - 1)) < PurePursuitConfig.FINAL_POSITION_TOLERANCE_MM) {
            notice = "already at that end, press " + (back ? "A to drive out" : "Y to drive back");
            return;
        }
        notice = "";
        points.set(0, new Position(here.getX(), here.getY(), h));
        waypoints = points;
        runningBack = back;

        AdaptivePurePursuitAction.clearInstanceRegistry();
        action = new AdaptivePurePursuitAction(driveTrain);
        action.setName("BrakeTuner_" + route.name() + (back ? "_back" : "_out"));
        action.setPlanStartPosition(here);
        action.setMaxTimeOutMS(RUN_TIMEOUT_MS);
        double hDeg = Math.toDegrees(h);
        for (int i = 1; i < waypoints.size(); i++) {
            action.addPosition(waypoints.get(i).getX(), waypoints.get(i).getY(), hDeg);
        }

        metrics = new BrakeRunMetrics(waypoints, PurePursuitConfig.FINAL_POSITION_TOLERANCE_MM,
                PurePursuitConfig.FINISH_MAX_VELOCITY_MM_PER_S);
        runCount++;
        outcome = "";
        estimatedMs = -1;
        phase = Phase.PLANNING;
        phaseTimer.reset();
    }

    private void stepRun() {
        if (kGamePad1.isBPressed()) {
            finishRun("ABORT");
            return;
        }
        double nowS = clock.seconds();
        switch (phase) {
            case PLANNING:
                action.updateCheckDone();
                // The follower drives as soon as the velocity profile exists and finishes its time estimate
                // while moving, so isPrecomputeDone() alone can lag the first driving loops.
                if (action.isPrecomputeDone() || isCommandingPower()) {
                    estimatedMs = action.getEstimatedPathTimeMS();
                    driveStartS = nowS;
                    phase = Phase.DRIVING;
                    phaseTimer.reset();
                } else if (phaseTimer.milliseconds() > PLAN_TIMEOUT_MS) {
                    finishRun("PLAN_TIMEOUT");
                }
                break;
            case DRIVING:
                action.updateCheckDone();
                recordSample(nowS);
                if (estimatedMs < 0) {
                    estimatedMs = action.getEstimatedPathTimeMS();
                }
                if (action.getIsDone()) {
                    elapsedS = nowS - driveStartS;
                    outcome = "DONE";
                    phase = Phase.TAIL;
                    phaseTimer.reset();
                } else if (phaseTimer.milliseconds() > RUN_TIMEOUT_MS + 500) {
                    action.setIsDone(true);
                    elapsedS = nowS - driveStartS;
                    outcome = "TIMEOUT";
                    phase = Phase.TAIL;
                    phaseTimer.reset();
                }
                break;
            case TAIL:
                driveTrain.setPower(0);
                recordSample(nowS);
                if (phaseTimer.milliseconds() >= TAIL_MS) {
                    finishRun(outcome);
                }
                break;
            default:
                break;
        }
    }

    private boolean isCommandingPower() {
        return driveTrain.getfLeftPower() != 0 || driveTrain.getfRightPower() != 0
                || driveTrain.getbLeftPower() != 0 || driveTrain.getbRightPower() != 0;
    }

    private void recordSample(double nowS) {
        Position p = SharedData.getOdometryWheelIMUPosition();
        Velocity v = SharedData.getOdometryWheelIMUVelocity();
        double speed = Math.hypot(v.getX(), v.getY()) * 1000; // mm/ms -> mm/s
        double t = nowS - driveStartS;
        metrics.addSample(t, p.getX(), p.getY(), p.getTheta(), speed);
        BrakeRunMetrics.Result r = metrics.result();
        Position target = waypoints.get(waypoints.size() - 1);
        trace.writeLine(String.format(Locale.US, "%.3f,%d,%s,%s,%b,%.1f,%.1f,%.2f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f",
                t, runCount, route.name(), runningBack ? "back" : "out", PurePursuitConfig.USE_VECTOR_BRAKING,
                p.getX(), p.getY(), Math.toDegrees(p.getTheta()), speed, r.peakCrossTrackMm, p.distanceTo(target),
                driveTrain.getfLeftPower(), driveTrain.getfRightPower(), driveTrain.getbLeftPower(),
                driveTrain.getbRightPower()));
    }

    private void finishRun(String result) {
        if (action != null) {
            action.setIsDone(true);
        }
        driveTrain.setPower(0);
        double elapsed = phase == Phase.PLANNING ? 0
                : phase == Phase.DRIVING ? clock.seconds() - driveStartS : elapsedS;
        lastElapsedS = elapsed;
        lastResult = metrics.result();
        outcome = result;
        String dir = runningBack ? "back" : "out";
        String params = String.format(Locale.US, "K_P=%.6f K_P_POS=%.3f STOPPING_ACCEL_FRACTION=%.3f K_D_HEADING=%.4f LATERAL_ACCEL=%.0f",
                PurePursuitConfig.K_P, PurePursuitConfig.K_P_POS, PurePursuitConfig.STOPPING_ACCEL_FRACTION,
                PurePursuitConfig.K_D_HEADING, PurePursuitConfig.LATERAL_ACCEL);
        lastLine = String.format(Locale.US, "run=%d path=%s dir=%s flag=%b outcome=%s elapsed_s=%.2f estimated_s=%.2f %s %s",
                runCount, route.name(), dir, PurePursuitConfig.USE_VECTOR_BRAKING, result, elapsed,
                estimatedMs / 1000.0, lastResult.keyValues(), params);
        KLog.d(LOG_TAG, () -> lastLine);
        summary.writeLine(String.format(Locale.US, "%d,%s,%s,%b,%s,%.3f,%.3f,%s,%.6f,%.3f,%.3f,%.4f,%.0f",
                runCount, route.name(), dir, PurePursuitConfig.USE_VECTOR_BRAKING, result, elapsed, estimatedMs / 1000.0,
                lastResult.csv(), PurePursuitConfig.K_P, PurePursuitConfig.K_P_POS,
                PurePursuitConfig.STOPPING_ACCEL_FRACTION, PurePursuitConfig.K_D_HEADING, PurePursuitConfig.LATERAL_ACCEL));
        try {
            trace.flush();
            summary.flush();
        } catch (IOException e) {
            KLog.e(LOG_TAG, "csv flush failed", e);
        }
        action = null;
        phase = Phase.IDLE;
    }

    private void showTelemetry() {
        telemetry.addData("Path", route.label);
        telemetry.addData("USE_VECTOR_BRAKING", PurePursuitConfig.USE_VECTOR_BRAKING);
        telemetry.addData("State", phase + (phase == Phase.IDLE ? "" : " run " + runCount));
        if (!notice.isEmpty()) {
            telemetry.addLine(notice);
        }
        telemetry.addData("Pose", SharedData.getOdometryWheelIMUPosition().toCompactString());
        telemetry.addData("K_P / K_P_POS", "%.6f / %.3f", PurePursuitConfig.K_P, PurePursuitConfig.K_P_POS);
        telemetry.addData("STOP_FRAC / K_D_HDG / LAT_ACCEL", "%.3f / %.4f / %.0f",
                PurePursuitConfig.STOPPING_ACCEL_FRACTION, PurePursuitConfig.K_D_HEADING, PurePursuitConfig.LATERAL_ACCEL);
        if (lastResult != null) {
            telemetry.addLine("--- last run ---");
            telemetry.addData("Outcome", outcome);
            telemetry.addData("Time", "%.2f s (estimated %.2f s)", lastElapsedS,
                    estimatedMs / 1000.0);
            telemetry.addData("Peak speed", "%.0f mm/s", lastResult.peakSpeedMmPerS);
            telemetry.addData("Overshoot", "%.1f mm", lastResult.overshootMm);
            telemetry.addData("Final error", "%.1f mm, %.2f deg", lastResult.finalPositionErrorMm, lastResult.finalHeadingErrorDeg);
            telemetry.addData("Settle", Double.isNaN(lastResult.settleTimeS) ? "never" : String.format(Locale.US, "%.2f s", lastResult.settleTimeS));
            telemetry.addData("Peak cross-track", "%.1f mm", lastResult.peakCrossTrackMm);
        }
        telemetry.addLine("dpad up/down path | A out | Y back | X flag | B abort");
        telemetry.update();
    }
}
