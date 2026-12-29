package org.firstinspires.ftc.teamcode.kalipsorobotics.test.navigation;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.odometry.DriveEncoderOdo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.FeedforwardFit;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.archive.PurePursuitConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Locale;

/**
 * System identification for the drivetrain feedforward (like FRC's SysId). It measures K_S, K_V
 * and K_A of
 *
 *     power = K_S * sign(velocity) + K_V * velocity + K_A * acceleration
 *
 * by driving the robot straight while the motor power ramps up, logging power and odometry, and
 * fitting the three constants with a multiple linear regression (FeedforwardFit has the math).
 * Units match PurePursuitConfig: power -1..1, mm/s, mm/s^2.
 *
 * There are four tests: a slow ramp and a fast ramp, each forward and backward. Run all four.
 * Why two ramp speeds: on one ramp the robot's acceleration is nearly constant, so the regression
 * can't tell "constant push for friction" (K_S) from "constant push for acceleration" (K_A).
 * A slow and a fast ramp have different accelerations, which separates them.
 *
 * How to use:
 *   1. Full battery. Point the robot down a straight, clear lane: it needs MAX_DISTANCE_MM plus
 *      about 1 m to stop. Backward tests drive back toward where the forward test started.
 *   2. A runs the selected test, then selects the next one. Re-run tests for more data.
 *   3. After at least one slow and one fast run, read K_S / K_V / K_A off the screen.
 *      Y puts them into PurePursuitConfig right away (not saved: copy them into the file).
 *
 * gamepad1:
 *   A             run the selected test
 *   X             abort the run (its data is thrown away)
 *   dpad up/down  pick the test
 *   Y             put the fitted constants into PurePursuitConfig (live, not saved)
 *   B             throw away all data and start over
 *
 * Files in RobotLogs: DriveSysIdTuner (the fitted points: power, velocity, acceleration, plus a
 * summary line per run) and DriveSysIdTunerRaw (every odometry sample of every run).
 * The constants are for motor power at the battery voltage of the test (shown on screen); the
 * drive code does not correct for voltage, so test near match voltage.
 *
 * Pattern source: PurePursuitTuningRunner.
 */
@Config
@TeleOp(name = "DriveSysIdTuner", group = "Test")
public class DriveSysIdTuner extends KOpMode {

    private static final String TAG = "DriveSysIdTuner";

    /** How fast the slow test raises motor power, power per second. */
    public static double SLOW_RAMP_POWER_PER_S = 0.25;
    /** How fast the fast test raises motor power, power per second. Lower it if the wheels spin. */
    public static double FAST_RAMP_POWER_PER_S = 1.0;
    /** The ramp stops rising here and holds, motor power (0..1). */
    public static double MAX_POWER = 0.7;
    /** A run ends when the robot has gone this far, mm. It then needs up to about 1 m more to stop. */
    public static double MAX_DISTANCE_MM = 1500;
    /** A run also ends after this long, ms. */
    public static double RUN_TIMEOUT_MS = 6000;
    /** Velocity and acceleration at a sample come from the odometry this long before and after it, ms. */
    public static double HALF_WINDOW_MS = 50;
    /** Data slower than this is not used, mm/s (near standstill, friction doesn't follow the equation). */
    public static double MIN_SPEED_MM_PER_S = 100;

    private static final String[] TEST_NAMES = {
            "Slow ramp forward", "Slow ramp backward", "Fast ramp forward", "Fast ramp backward"
    };

    private static boolean isFastTest(int index) {
        return index >= 2;
    }

    private static double testDirection(int index) {
        return index % 2 == 0 ? 1 : -1;
    }

    /** A run needs at least this many fitted points to count as a slow/fast run. */
    private static final int MIN_POINTS_PER_RUN = 10;
    /** Odometry is waited on this long per loop, ms, and this many misses in a row abort the run. */
    private static final long ODOMETRY_WAIT_MS = 50;
    private static final int MAX_ODOMETRY_MISSES = 5;
    private static final double HEADING_DRIFT_WARN_DEG = 10;
    private static final double TELEMETRY_PERIOD_SEC = 0.1;

    private DriveTrain driveTrain;
    private KFileWriter pointsFile;
    private KFileWriter rawFile;
    private final FeedforwardFit fit = new FeedforwardFit();
    private FeedforwardFit.Result result = null;
    private int testIndex = 0;
    private int runNumber = 0;
    private int slowRuns = 0;
    private int fastRuns = 0;
    private double voltageSum = 0;
    private int voltageCount = 0;
    private String status = "";
    private final Deque<String> recentSummaries = new ArrayDeque<>();

    @Override
    protected void initializeRobot() {
        super.initializeRobot();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        DriveTrain.setInstanceNull();
        driveTrain = DriveTrain.getInstance(opModeUtilities);
        IMUModule.setInstanceNull();
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        DriveEncoderOdo.setInstanceNull();
        OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule, new Position(0, 0, 0));

        try {
            pointsFile = new KFileWriter(TAG, opModeUtilities);
            pointsFile.writeLine("run,test,t_s,power,velocity_mm_s,accel_mm_s2");
            rawFile = new KFileWriter(TAG + "Raw", opModeUtilities);
            rawFile.writeLine("run,test,t_s,distance_mm,power,voltage");
        } catch (RuntimeException e) {
            KLog.e(TAG, "Failed to open log files", e);
            if (pointsFile != null) pointsFile.close();
            pointsFile = null;
            rawFile = null;
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        telemetry.addLine("DriveSysIdTuner: the robot drives by itself.");
        telemetry.addData("Clear lane needed", "%.0f mm straight ahead", MAX_DISTANCE_MM + 1000);
        telemetry.addLine("Press START, then A to run each test.");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                opModeUtilities.clearBulkCache();
                handleMenuButtons();
                if (kGamePad1.isButtonAFirstPressed()) {
                    runTest(testIndex);
                }
                showMenu();
                sleep(20);
            }
        } finally {
            driveTrain.setPower(0);
            if (pointsFile != null) pointsFile.close();
            if (rawFile != null) rawFile.close();
            cleanupRobot();
        }
    }

    // ============================ One run ============================

    private void runTest(int index) throws InterruptedException {
        // Settings are read once, so a dashboard change mid-run can't bend the ramp.
        String name = TEST_NAMES[index];
        double direction = testDirection(index);
        double rampPerSec = isFastTest(index) ? FAST_RAMP_POWER_PER_S : SLOW_RAMP_POWER_PER_S;
        double maxPower = Math.min(1.0, MAX_POWER);
        double maxDistance = MAX_DISTANCE_MM;
        double timeoutSec = RUN_TIMEOUT_MS / 1000.0;
        if (!(rampPerSec > 0) || !(maxPower > 0) || !(maxDistance > 0) || !(timeoutSec > 0)) {
            status = "Not run: ramp, MAX_POWER, MAX_DISTANCE_MM and RUN_TIMEOUT_MS must all be above 0";
            return;
        }

        PositionHistory.Motion startPose = SharedData.getOdometryWheelIMUMotion(80);
        if (startPose == null) {
            status = "Not run: no odometry yet";
            return;
        }
        runNumber++;
        // Distance is measured along the direction the robot faces at the start.
        double forwardX = Math.cos(startPose.theta), forwardY = Math.sin(startPose.theta);

        List<double[]> samples = new ArrayList<>(); // {t s, distance mm, power applied, voltage}
        long startNanos = System.nanoTime();
        long lastSampleNanos = startPose.sampleNanos;
        // The power the motors have now, the one before it, and when it changed. An odometry
        // sample can be from just before the latest change, so it gets the power of its own time.
        double power = 0, previousPower = 0;
        long powerSetNanos = startNanos;

        double distance = 0, peakSpeed = 0, headingDriftDeg = 0, elapsedSec = 0, lastTelemetrySec = 0;
        int odometryMisses = 0;
        String endReason = null;
        boolean aborted = false;

        KLog.d(TAG, () -> String.format(Locale.US, "run %d %s start: ramp %.3f power/s, max power %.2f, max distance %.0f mm",
                runNumber, name, rampPerSec, maxPower, maxDistance));

        while (endReason == null) {
            if (!opModeIsActive()) {
                aborted = true;
                endReason = "OpMode stopped";
                break;
            }
            if (gamepad1.x) {
                aborted = true;
                endReason = "X pressed";
                break;
            }
            opModeUtilities.clearBulkCache();

            // One loop per odometry sample.
            if (!SharedData.awaitOdometrySampleAfter(lastSampleNanos, ODOMETRY_WAIT_MS)) {
                odometryMisses++;
                if (odometryMisses >= MAX_ODOMETRY_MISSES) {
                    aborted = true;
                    endReason = "odometry stopped updating";
                }
                continue;
            }
            odometryMisses = 0;
            PositionHistory.Motion m = SharedData.getOdometryWheelIMUMotion(80);
            if (m == null || m.sampleNanos <= lastSampleNanos) {
                continue;
            }
            lastSampleNanos = m.sampleNanos;

            distance = (m.x - startPose.x) * forwardX + (m.y - startPose.y) * forwardY;
            double speed = (m.vx * forwardX + m.vy * forwardY) * 1000; // mm/s, live estimate for the screen only
            peakSpeed = Math.max(peakSpeed, Math.abs(speed));
            headingDriftDeg = Math.toDegrees(MathFunctions.angleWrapRad(m.theta - startPose.theta));

            SharedData.refreshVoltage(hardwareMap);
            double voltage = SharedData.getVoltage();
            double powerAtSample = m.sampleNanos >= powerSetNanos ? power : previousPower;
            samples.add(new double[]{(m.sampleNanos - startNanos) / 1e9, distance, powerAtSample, voltage});

            elapsedSec = (System.nanoTime() - startNanos) / 1e9;
            if (Math.abs(distance) >= maxDistance) {
                endReason = "reached MAX_DISTANCE_MM";
            } else if (elapsedSec >= timeoutSec) {
                endReason = "reached RUN_TIMEOUT_MS";
            } else {
                double newPower = direction * Math.min(maxPower, rampPerSec * elapsedSec);
                long before = System.nanoTime();
                driveTrain.setPower(newPower);
                long after = System.nanoTime();
                previousPower = power;
                power = newPower;
                powerSetNanos = (before + after) / 2;
            }

            // Dashboard graphs. Not every loop: sending telemetry is slow and would thin out the samples.
            if (elapsedSec - lastTelemetrySec >= TELEMETRY_PERIOD_SEC) {
                lastTelemetrySec = elapsedSec;
                telemetry.addData("power", power);
                telemetry.addData("speed", speed);
                telemetry.addData("distance", distance);
                telemetry.addData("Running", "%s (X = abort)", name);
                telemetry.update();
            }
        }
        driveTrain.setPower(0);
        waitUntilStopped();

        double seconds = elapsedSec;
        double finalDistance = distance, finalPeak = peakSpeed, finalDrift = headingDriftDeg;
        String reason = endReason;
        if (aborted) {
            String summary = String.format(Locale.US, "#%d %s ABORTED (%s): data thrown away", runNumber, name, reason);
            finishRun(summary);
            return;
        }

        int n = samples.size();
        double[] t = new double[n], d = new double[n], p = new double[n];
        for (int i = 0; i < n; i++) {
            t[i] = samples.get(i)[0];
            d[i] = samples.get(i)[1];
            p[i] = samples.get(i)[2];
            if (p[i] != 0) { // battery voltage while driving, for the average on the screen
                voltageSum += samples.get(i)[3];
                voltageCount++;
            }
        }
        double msPerSample = n > 1 ? (t[n - 1] - t[0]) * 1000 / (n - 1) : 0;
        List<FeedforwardFit.DataPoint> points = fit.addRun(t, d, p, HALF_WINDOW_MS / 1000.0, MIN_SPEED_MM_PER_S);
        if (points.size() >= MIN_POINTS_PER_RUN) {
            if (isFastTest(index)) fastRuns++;
            else slowRuns++;
        }
        result = fit.solve();

        if (rawFile != null) {
            for (double[] s : samples) {
                rawFile.writeLine(String.format(Locale.US, "%d,%s,%.4f,%.2f,%.4f,%.2f", runNumber, name, s[0], s[1], s[2], s[3]));
            }
        }
        if (pointsFile != null) {
            for (FeedforwardFit.DataPoint point : points) {
                pointsFile.writeLine(String.format(Locale.US, "%d,%s,%.4f,%.4f,%.1f,%.1f",
                        runNumber, name, point.tSec, point.power, point.velocity, point.acceleration));
            }
        }

        String problem = "";
        if (points.size() < MIN_POINTS_PER_RUN) {
            problem = Math.abs(finalDistance) > 100 && Math.signum(finalDistance) != direction
                    ? " NOT USED: the robot moved opposite to the motor power (check motor and odometry directions)"
                    : " NOT USED: too few usable points (did the robot move? if ms/sample is over 20, raise HALF_WINDOW_MS)";
        } else if (Math.abs(finalDrift) > HEADING_DRIFT_WARN_DEG) {
            problem = " WARNING: the robot turned a lot, the data may be off";
        }
        String summary = String.format(Locale.US, "#%d %s: %d points (%.0f ms/sample), %.0f mm in %.1f s, peak %.0f mm/s, turned %.1f deg, %s.%s",
                runNumber, name, points.size(), msPerSample, finalDistance, seconds, finalPeak, finalDrift, reason, problem);
        finishRun(summary);
        if (points.size() >= MIN_POINTS_PER_RUN) {
            testIndex = (index + 1) % TEST_NAMES.length; // on to the next test; a run that wasn't used stays selected
        }
    }

    private void finishRun(String summary) {
        status = "";
        String fitLine = fitString();
        KLog.d(TAG, () -> summary + " | " + fitLine);
        if (pointsFile != null) pointsFile.writeLine("# " + summary + " | " + fitLine);
        recentSummaries.addFirst(summary);
        while (recentSummaries.size() > 4) recentSummaries.removeLast();
    }

    /** Waits for the robot to coast to a stop (at most 2 s), so the next run starts from rest. */
    private void waitUntilStopped() {
        long startNanos = System.nanoTime();
        while (opModeIsActive()) {
            double ms = (System.nanoTime() - startNanos) / 1e6;
            PositionHistory.Motion m = SharedData.getOdometryWheelIMUMotion(80);
            double speed = m == null ? 0 : Math.hypot(m.vx, m.vy) * 1000; // mm/s
            if (ms > 2000 || (ms > 300 && speed < 20)) {
                return;
            }
            telemetry.addLine("Stopping...");
            telemetry.update();
            sleep(20);
        }
    }

    // ============================ Menu + result ============================

    private void handleMenuButtons() {
        if (kGamePad1.isDpadUpFirstPressed()) {
            testIndex = (testIndex + TEST_NAMES.length - 1) % TEST_NAMES.length;
        } else if (kGamePad1.isDpadDownFirstPressed()) {
            testIndex = (testIndex + 1) % TEST_NAMES.length;
        }
        if (kGamePad1.isButtonBFirstPressed()) {
            fit.clear();
            result = null;
            slowRuns = 0;
            fastRuns = 0;
            voltageSum = 0;
            voltageCount = 0;
            recentSummaries.clear();
            status = "All data thrown away";
            KLog.d(TAG, "all data cleared");
            if (pointsFile != null) pointsFile.writeLine("# all data cleared: the fit starts over from the next run");
        }
        if (kGamePad1.isButtonYFirstPressed()) {
            applyResult();
        }
    }

    /** True when the fit can be trusted enough to use. */
    private boolean resultIsUsable() {
        return result != null && result.isPhysical() && slowRuns > 0 && fastRuns > 0;
    }

    private void applyResult() {
        if (!resultIsUsable()) {
            status = "Not applied: no usable fit yet";
            return;
        }
        String before = String.format(Locale.US, "K_S=%.4f K_V=%.7f K_A=%.8f",
                PurePursuitConfig.K_S, PurePursuitConfig.K_V, PurePursuitConfig.K_A);
        PurePursuitConfig.K_S = result.kS;
        PurePursuitConfig.K_V = result.kV;
        PurePursuitConfig.K_A = result.kA;
        status = "Applied to PurePursuitConfig (not saved: copy the numbers into PurePursuitConfig.java)";
        String line = "applied to PurePursuitConfig: " + fitString() + " (was " + before + ")";
        KLog.d(TAG, () -> line);
        if (pointsFile != null) pointsFile.writeLine("# " + line);
    }

    private double averageVoltage() {
        return voltageCount == 0 ? SharedData.getVoltage() : voltageSum / voltageCount;
    }

    private String fitString() {
        if (result == null) {
            return String.format(Locale.US, "no fit yet (%d points)", fit.numPoints());
        }
        return String.format(Locale.US, "K_S=%.4f K_V=%.7f K_A=%.8f (%d points, R^2 %.3f, rms error %.3f power, battery %.1f V, %d slow + %d fast runs)",
                result.kS, result.kV, result.kA, result.points, result.rSquared, result.rmsError,
                averageVoltage(), slowRuns, fastRuns);
    }

    private void showMenu() {
        telemetry.addData("Test (dpad up/down)", "%d: %s", testIndex, TEST_NAMES[testIndex]);
        telemetry.addLine("A run   X abort   Y use constants   B clear data");
        telemetry.addData("Runs used", "%d slow, %d fast (need at least 1 of each)", slowRuns, fastRuns);
        if (!status.isEmpty()) {
            telemetry.addLine(status);
        }

        if (result == null) {
            telemetry.addData("Fit", "not yet (%d points)", fit.numPoints());
        } else {
            if (slowRuns == 0 || fastRuns == 0) {
                telemetry.addLine("NOT READY: one ramp speed can't tell K_S from K_A. Run a slow AND a fast test.");
            } else if (!result.isPhysical()) {
                telemetry.addLine("BAD FIT: a constant came out negative. Check the runs below, B to start over.");
            } else if (result.rSquared < 0.95) {
                telemetry.addLine("POOR FIT (R^2 under 0.95): wheel slip, a bump or a turn? B to start over.");
            }
            telemetry.addData("K_S", "%.4f   (PurePursuitConfig now %.4f)", result.kS, PurePursuitConfig.K_S);
            telemetry.addData("K_V", "%.7f   (PurePursuitConfig now %.7f)", result.kV, PurePursuitConfig.K_V);
            telemetry.addData("K_A", "%.8f   (PurePursuitConfig now %.8f)", result.kA, PurePursuitConfig.K_A);
            telemetry.addData("Fit", "%d points, R^2 %.3f, rms error %.3f power, battery %.1f V",
                    result.points, result.rSquared, result.rmsError, averageVoltage());
            if (result.isPhysical()) {
                telemetry.addData("Top speed at full power", "%.0f mm/s (from the fit)", (1 - result.kS) / result.kV);
            }
        }
        for (String s : recentSummaries) {
            telemetry.addLine(s);
        }
        telemetry.update();
    }
}

