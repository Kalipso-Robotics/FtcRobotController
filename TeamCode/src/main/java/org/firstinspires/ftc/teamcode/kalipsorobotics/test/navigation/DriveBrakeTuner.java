package org.firstinspires.ftc.teamcode.kalipsorobotics.test.navigation;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.Odometry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.PurePursuitConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.test.DriveStepFit;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KMotor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Optional;

/**
 * Open-loop step and brake test that measures the drivetrain constants the pure pursuit braking needs.
 * Pattern sources: AdaptivePurePursuitRobotData (speed from odometry in a KOpMode), DriveTrainKsTuner (run state
 * machine and CSV), AdaptivePurePursuitTest (starting odometry). The math is DriveStepFit.
 *
 * SUPERVISED USE ONLY. Each run drives the robot open loop, up to MAX_RUN_MM from where it started and then it
 * coasts or brakes to a stop, so keep about 2.5 m of clear floor along the axis being tested and stand beside the
 * robot. Hold gamepad B at any time to abort: the motors go to 0 and the run is discarded. Every run also has a
 * time limit, power is cut if odometry shows no motion half a second into the step, and the motors are zeroed when
 * the OpMode stops or throws. MAX_RUN_MM is on the dashboard: the higher powers need a longer run to reach a plateau.
 *
 * Controls: dpad left/right picks the axis (forward, strafe), dpad up/down picks the step power, A starts a run.
 * The motors stay in DrivetrainConfig.zeroPowerBehavior, the mode matches use.
 *
 * Output: per run and aggregated lines in telemetry and KLog to paste into PurePursuitConfig. Every power is first
 * converted to the power that gives the same motor voltage at the reference battery voltage (the inverse of the
 * scaling the vector-braking follower applies), so the constants do not depend on the battery the test ran on.
 * Aggregates: K_V is the slope of power against plateau speed over the forward runs, so static power lands in the
 * intercept and is not counted again on top of K_S_FORWARD; with one forward power it falls back to power / plateau,
 * which includes static power. STRAFE_GAIN is the strafe slope / forward slope, with the plateau ratio as the
 * one-power fallback. MAX_WHEEL_VELOCITY is plateau / power of the highest-power forward run, K_P_POS is 1 / mean
 * rise time over all runs that reached a plateau, and MAX_DECELERATION is the lower of the two axes' mean v^2/(2d).
 * CSV (RobotLogs): one "sample" row per loop and one "summary" row per run.
 */
@Config
@TeleOp(name = "DriveBrakeTuner", group = "Test")
public class DriveBrakeTuner extends KOpMode {
    private static final String LOG_TAG = "DriveBrakeTuner";

    public static double MAX_RUN_MM = 1500; // safety cut: the step ends here even if the speed never went flat
    private static final double MAX_STEP_S = 3.0;
    private static final double MAX_BRAKE_S = 3.0;
    private static final double NO_MOTION_CHECK_S = 0.5;
    private static final double NO_MOTION_MM = 20;
    private static final double[] POWERS = {0.4, 0.6, 0.8, 1.0};
    private static final double MIN_PLATEAU_MM_PER_S = 100;
    private static final double STOPPED_MM_PER_S = 30;
    private static final double STOPPED_FOR_S = 0.2;
    private static final int LOOP_MS = 10;

    private enum Axis {
        FORWARD, STRAFE;

        Axis other() {
            return this == FORWARD ? STRAFE : FORWARD;
        }
    }

    private enum Phase {IDLE, STEP, BRAKE}

    private DriveTrain driveTrain;
    private KFileWriter fileWriter;

    private final DriveStepFit.StepResult[][] results = new DriveStepFit.StepResult[Axis.values().length][POWERS.length];
    private final double[][] referencePower = new double[Axis.values().length][POWERS.length];

    private Axis axis = Axis.FORWARD;
    private int powerIdx = 0;
    private Phase phase = Phase.IDLE;
    private final ElapsedTime runTimer = new ElapsedTime();
    private final List<DriveStepFit.Sample> samples = new ArrayList<>();
    private Position runStart;
    private double cutTimeS;
    private double cutVoltage;
    private String cutReason = "";
    private double stoppedSinceS = Double.NaN;
    private String lastRunLine = "no run yet";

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
        try {
            fileWriter = new KFileWriter("DriveBrakeTuner", opModeUtilities);
            writeLine("type,axis,power,voltage,tS,distanceMm,speedMmPerS,plateauMmPerS,riseTimeS,cutSpeedMmPerS,stopDistanceMm,decelMmPerS2,note");
        } catch (RuntimeException e) {
            KLog.e(LOG_TAG, "event=csv_init_failed", e);
            fileWriter = null;
        }

        telemetry.addLine("DriveBrakeTuner: supervised, keep 2.5 m of clear floor, hold B to abort");
        telemetry.addData("CSV", fileWriter != null ? "ready" : "FAILED TO CREATE");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                SharedData.refreshVoltage(hardwareMap);
                if (kGamePad1.isBPressed()) {
                    abortRun();
                } else {
                    step();
                }
                sendTelemetry();
                sleep(LOOP_MS);
            }
        } finally {
            driveTrain.setPower(0);
            if (fileWriter != null) {
                fileWriter.close();
            }
            cleanupRobot();
        }
    }

    private void step() {
        if (phase == Phase.IDLE) {
            if (kGamePad1.isDpadLeftFirstPressed() | kGamePad1.isDpadRightFirstPressed()) {
                axis = axis.other();
            }
            if (kGamePad1.isDpadUpFirstPressed()) {
                powerIdx = Math.min(powerIdx + 1, POWERS.length - 1);
            }
            if (kGamePad1.isDpadDownFirstPressed()) {
                powerIdx = Math.max(powerIdx - 1, 0);
            }
            if (kGamePad1.isButtonAFirstPressed() && currentSpeed() < STOPPED_MM_PER_S) {
                startRun();
            }
            return;
        }

        double t = runTimer.seconds();
        double speed = currentSpeed();
        double distance = runStart.distanceTo(SharedData.getOdometryWheelIMUPosition());
        samples.add(new DriveStepFit.Sample(t, distance, speed));
        writeLine(String.format(Locale.US, "sample,%s,%.2f,%.2f,%.3f,%.1f,%.1f,,,,,,", axis, POWERS[powerIdx],
                SharedData.getVoltage(), t, distance, speed));

        if (phase == Phase.STEP) {
            String reason = stepCutReason(t, distance, speed);
            if (reason != null) {
                cutPower(t, reason);
            }
        } else if (isStopped(t, speed) || t - cutTimeS >= MAX_BRAKE_S) {
            finishRun();
        }
    }

    private String stepCutReason(double t, double distance, double speed) {
        if (speed >= MIN_PLATEAU_MM_PER_S
                && DriveStepFit.isFlat(samples, t, DriveStepFit.FLAT_WINDOW_S, DriveStepFit.FLAT_TOLERANCE)) {
            return "plateau";
        }
        if (distance >= MAX_RUN_MM) {
            return "distance_limit";
        }
        // The distance limit only protects the run while odometry reports motion.
        if (t >= NO_MOTION_CHECK_S && distance < NO_MOTION_MM) {
            return "no_odometry_motion";
        }
        return t >= MAX_STEP_S ? "time_limit" : null;
    }

    private boolean isStopped(double t, double speed) {
        if (speed >= STOPPED_MM_PER_S) {
            stoppedSinceS = Double.NaN;
            return false;
        }
        if (Double.isNaN(stoppedSinceS)) {
            stoppedSinceS = t;
        }
        return t - stoppedSinceS >= STOPPED_FOR_S;
    }

    private void startRun() {
        samples.clear();
        runStart = SharedData.getOdometryWheelIMUPosition();
        stoppedSinceS = Double.NaN;
        phase = Phase.STEP;
        double power = POWERS[powerIdx];
        KLog.d(LOG_TAG, () -> String.format(Locale.US, "event=run_start axis=%s power=%.2f voltage=%.2f", axis, power,
                SharedData.getVoltage()));
        runTimer.reset();
        if (axis == Axis.FORWARD) {
            driveTrain.setPower(power, power, power, power);
        } else {
            driveTrain.setPower(power, -power, -power, power);
        }
    }

    private void cutPower(double t, String reason) {
        driveTrain.setPower(0);
        cutTimeS = t;
        cutReason = reason;
        cutVoltage = SharedData.getVoltage();
        phase = Phase.BRAKE;
        KLog.d(LOG_TAG, () -> String.format(Locale.US, "event=power_cut axis=%s tS=%.3f reason=%s", axis, t, reason));
    }

    private void finishRun() {
        phase = Phase.IDLE;
        double power = POWERS[powerIdx];
        Optional<DriveStepFit.StepResult> analysis = DriveStepFit.analyze(samples, cutTimeS);
        if (!analysis.isPresent()) {
            lastRunLine = String.format(Locale.US, "%s %.2f: no result (too few samples, no motion, or not stopped), cut=%s",
                    axis, power, cutReason);
            KLog.d(LOG_TAG, () -> "event=run_failed " + lastRunLine);
            writeLine(String.format(Locale.US, "summary,%s,%.2f,%.2f,,,,,,,,,no_result_%s", axis, power, cutVoltage, cutReason));
            flushCsv();
            return;
        }
        DriveStepFit.StepResult r = analysis.get();
        double refPower = power / KMotor.voltageScale(cutVoltage, PurePursuitConfig.DRIVE_VOLTAGE_COMP_EXPONENT);
        results[axis.ordinal()][powerIdx] = r;
        referencePower[axis.ordinal()][powerIdx] = refPower;
        lastRunLine = String.format(Locale.US,
                "%s %.2f V=%.2f cut=%s plateau=%.0f mm/s power/speed=%.6f tau=%.3f s decel=%.0f mm/s^2 stop=%.0f mm",
                axis, power, cutVoltage, cutReason, r.plateauSpeedMmPerS, refPower / r.plateauSpeedMmPerS, r.riseTimeS,
                r.decelMmPerS2, r.stopDistanceMm);
        KLog.d(LOG_TAG, () -> "event=run_done " + lastRunLine);
        writeLine(String.format(Locale.US, "summary,%s,%.2f,%.2f,,,,%.1f,%.4f,%.1f,%.1f,%.1f,%s", axis, power, cutVoltage,
                r.plateauSpeedMmPerS, r.riseTimeS, r.cutSpeedMmPerS, r.stopDistanceMm, r.decelMmPerS2, cutReason));
        flushCsv();
        for (String line : configLines()) {
            KLog.d(LOG_TAG, () -> "event=config " + line);
        }
    }

    private void abortRun() {
        driveTrain.setPower(0);
        if (phase != Phase.IDLE) {
            phase = Phase.IDLE;
            lastRunLine = "aborted with B, run discarded";
            KLog.d(LOG_TAG, () -> "event=run_aborted axis=" + axis);
        }
    }

    private List<String> configLines() {
        List<String> lines = new ArrayList<>();
        double kvSum = 0;
        int kvCount = 0;
        double maxVelocity = Double.NaN;
        double tauSum = 0;
        int tauCount = 0;
        double[] decelSum = new double[Axis.values().length];
        int[] decelCount = new int[Axis.values().length];
        double ratioSum = 0;
        int ratioCount = 0;
        List<List<Double>> speeds = new ArrayList<>();
        List<List<Double>> powers = new ArrayList<>();
        for (int a = 0; a < Axis.values().length; a++) {
            speeds.add(new ArrayList<>());
            powers.add(new ArrayList<>());
        }

        for (int a = 0; a < Axis.values().length; a++) {
            for (int p = 0; p < POWERS.length; p++) {
                DriveStepFit.StepResult r = results[a][p];
                if (r == null) {
                    continue;
                }
                decelSum[a] += r.decelMmPerS2;
                decelCount[a]++;
                if (!r.plateauReached) {
                    continue;
                }
                tauSum += r.riseTimeS;
                tauCount++;
                speeds.get(a).add(r.plateauSpeedMmPerS);
                powers.get(a).add(referencePower[a][p]);
                double gain = r.plateauSpeedMmPerS / referencePower[a][p];
                if (a == Axis.FORWARD.ordinal()) {
                    kvSum += 1 / gain;
                    kvCount++;
                    maxVelocity = gain; // POWERS ascend, so the last one wins
                }
                DriveStepFit.StepResult strafe = results[Axis.STRAFE.ordinal()][p];
                if (a == Axis.FORWARD.ordinal() && strafe != null && strafe.plateauReached) {
                    ratioSum += gain / (strafe.plateauSpeedMmPerS / referencePower[Axis.STRAFE.ordinal()][p]);
                    ratioCount++;
                }
            }
        }

        Optional<DriveStepFit.LineFit> forwardFit = positiveSlope(speeds.get(Axis.FORWARD.ordinal()), powers.get(Axis.FORWARD.ordinal()));
        Optional<DriveStepFit.LineFit> strafeFit = positiveSlope(speeds.get(Axis.STRAFE.ordinal()), powers.get(Axis.STRAFE.ordinal()));

        lines.add(format("MAX_WHEEL_VELOCITY", maxVelocity, "%.0f", " // mm/s at power 1"));
        if (forwardFit.isPresent()) {
            lines.add(format("K_V", forwardFit.get().slope, "%.6f", String.format(Locale.US,
                    " // slope fit, static intercept %.3f", forwardFit.get().intercept)));
        } else {
            lines.add(format("K_V", kvCount > 0 ? kvSum / kvCount : Double.NaN, "%.6f",
                    " // one power only, includes static power: run a second forward power"));
        }
        lines.add(format("K_P_POS", tauCount > 0 ? tauCount / tauSum : Double.NaN, "%.2f", " // 1/s"));
        double forwardDecel = decelCount[0] > 0 ? decelSum[0] / decelCount[0] : Double.NaN;
        double strafeDecel = decelCount[1] > 0 ? decelSum[1] / decelCount[1] : Double.NaN;
        double decel = Double.isNaN(forwardDecel) ? strafeDecel
                : Double.isNaN(strafeDecel) ? forwardDecel : Math.min(forwardDecel, strafeDecel);
        String axes = decelCount[0] > 0 && decelCount[1] > 0 ? "" : " // only one axis measured";
        lines.add(format("MAX_DECELERATION", decel, "%.0f", axes));
        if (forwardFit.isPresent() && strafeFit.isPresent()) {
            lines.add(format("STRAFE_GAIN", strafeFit.get().slope / forwardFit.get().slope, "%.3f", " // slope ratio"));
        } else {
            lines.add(format("STRAFE_GAIN", ratioCount > 0 ? ratioSum / ratioCount : Double.NaN, "%.3f",
                    " // plateau ratio, includes static power: run two powers on both axes"));
        }

        for (Axis a : Axis.values()) {
            List<DriveStepFit.StepResult> axisRuns = new ArrayList<>();
            for (DriveStepFit.StepResult r : results[a.ordinal()]) {
                if (r != null) {
                    axisRuns.add(r);
                }
            }
            Optional<DriveStepFit.StoppingFit> fit = DriveStepFit.fitStopping(axisRuns);
            lines.add(fit.isPresent()
                    ? String.format(Locale.US, "stopping fit %s: d = %.5f*v + %.7f*v^2 (mm, mm/s)", a, fit.get().k1, fit.get().k2)
                    : "stopping fit " + a + ": needs two runs at different powers");
        }
        return lines;
    }

    private static Optional<DriveStepFit.LineFit> positiveSlope(List<Double> speeds, List<Double> powers) {
        return DriveStepFit.fitLine(speeds, powers).filter(fit -> fit.slope > 0);
    }

    private static String format(String name, double value, String valueFormat, String note) {
        return Double.isNaN(value) ? name + " = not measured yet"
                : name + " = " + String.format(Locale.US, valueFormat, value) + ";" + note;
    }

    private void sendTelemetry() {
        telemetry.addLine("Supervised: 2.5 m clear floor. Dpad L/R axis, U/D power, A run, hold B abort.");
        telemetry.addData("Selected", String.format(Locale.US, "%s at power %.2f", axis, POWERS[powerIdx]));
        telemetry.addData("Phase", phase + (phase == Phase.IDLE ? "" : String.format(Locale.US, " t=%.2f s", runTimer.seconds())));
        telemetry.addData("Speed mm/s", String.format(Locale.US, "%.0f", currentSpeed()));
        telemetry.addData("Voltage", String.format(Locale.US, "%.2f", SharedData.getVoltage()));
        telemetry.addData("Last run", lastRunLine);
        for (String line : configLines()) {
            telemetry.addLine(line);
        }
        telemetry.update();
    }

    private static double currentSpeed() {
        Velocity v = SharedData.getOdometryWheelIMUVelocity();
        return Math.hypot(v.getX(), v.getY()) * 1000.0; // mm/ms to mm/s
    }

    private void writeLine(String line) {
        if (fileWriter != null) {
            fileWriter.writeLine(line);
        }
    }

    private void flushCsv() {
        if (fileWriter == null) {
            return;
        }
        try {
            fileWriter.flush();
        } catch (IOException e) {
            KLog.e(LOG_TAG, "event=csv_flush_failed", e);
        }
    }
}
