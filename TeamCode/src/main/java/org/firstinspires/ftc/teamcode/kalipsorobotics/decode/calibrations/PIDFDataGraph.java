package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.calibrations;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.ArrayList;
import java.util.List;

/**
 * Before/after PIDF flywheel data for a graph (pythonScripts/pidf_rps_graph.py). Not a tuner: nothing changes ShooterConfig.
 *
 * Press start, keep the robot still with no balls in. For every target RPS, every trial, it runs each mode:
 *   OFF = the pre-PIDF way: fixed open-loop power = OPEN_LOOP_POWER_PER_RPS * target. No feedback, no voltage compensation.
 *   ON  = shooter.goToRPS(target), the same PIDF + voltage compensation TeleOp uses.
 * Each run settles SETTLE_MS, then records min / max / avg RPS for SAMPLE_MS. Modes alternate so battery sag hits both alike.
 * One CSV row per run: RobotLogs/PIDFDataGraph_<date>.csv
 *   adb pull /sdcard/Android/data/com.qualcomm.ftcrobotcontroller/files/RobotLogs/ ~/OdometryLog/
 *   python3 pythonScripts/pidf_rps_graph.py ~/OdometryLog/PIDFDataGraph_*.csv
 */
@Config
@Disabled
@TeleOp(name = "PIDFDataGraph", group = "Data")
public class PIDFDataGraph extends KOpMode {
    private static final String TAG = "PIDFDataGraph";

    /** BOTH, OFF or ON: which modes to run. */
    public static String MODE = "BOTH";
    public static double START_RPS = 20;
    public static double END_RPS = 60;
    public static double STEP_RPS = 5;
    public static int TRIALS = 3;
    public static double SETTLE_MS = 2000;
    public static double SAMPLE_MS = 3000;
    /** Full power reached ~77 RPS in the 2025-11-18 MotorPowerRPSData sweeps, so 1/77 power per RPS. */
    public static double OPEN_LOOP_POWER_PER_RPS = 1 / 77.0;

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Shooter shooter = new Shooter(opModeUtilities);

        List<Object[]> runs = new ArrayList<>(); // {pidfOn, target, trial}
        for (double target = START_RPS; target <= END_RPS + 1e-9; target += STEP_RPS) {
            for (int trial = 1; trial <= TRIALS; trial++) {
                if (!MODE.equals("ON")) runs.add(new Object[]{false, target, trial});
                if (!MODE.equals("OFF")) runs.add(new Object[]{true, target, trial});
            }
        }

        telemetry.addLine(String.format("PIDFDataGraph: %d runs, ~%.0f s. Robot still, no balls. Press start.",
                runs.size(), runs.size() * (SETTLE_MS + SAMPLE_MS) / 1000));
        telemetry.update();
        waitForStart();

        KFileWriter writer = new KFileWriter("PIDFDataGraph", opModeUtilities);
        writer.writeLine("Mode,targetRPS,trial,MIN_RPS,MAX_RPS,AVG_RPS,Battery_Voltage,samples");

        for (int i = 0; i < runs.size() && opModeIsActive(); i++) {
            boolean pidfOn = (boolean) runs.get(i)[0];
            double target = (double) runs.get(i)[1];
            int trial = (int) runs.get(i)[2];
            double min = Double.POSITIVE_INFINITY, max = Double.NEGATIVE_INFINITY, sum = 0, voltSum = 0;
            int n = 0;
            long startMs = System.currentTimeMillis();

            while (opModeIsActive()) {
                opModeUtilities.clearBulkCache();
                double elapsed = System.currentTimeMillis() - startMs;
                if (elapsed > SETTLE_MS + SAMPLE_MS) break;

                double rps;
                if (pidfOn) {
                    rps = shooter.getShooterMotor().goToRPS(target); // the PIDF loop Shooter.goToRPS runs
                } else {
                    shooter.getShooterMotor().setPower(OPEN_LOOP_POWER_PER_RPS * target);
                    rps = shooter.getRPS();
                }
                if (elapsed >= SETTLE_MS) {
                    min = Math.min(min, rps);
                    max = Math.max(max, rps);
                    sum += rps;
                    voltSum += SharedData.getVoltage();
                    n++;
                }

                telemetry.addData("run", "%d / %d", i + 1, runs.size());
                telemetry.addData("mode", pidfOn ? "PIDF ON" : "PIDF OFF (open loop)");
                telemetry.addData("target / rps", "%.1f / %.2f", target, rps);
                telemetry.addData("phase", elapsed < SETTLE_MS ? "settling" : "sampling");
                telemetry.addData("voltage", "%.2f", SharedData.getVoltage());
                telemetry.update();
                updateActions(); // refreshes battery voltage
            }

            if (n > 0) {
                String row = String.format("%s,%.1f,%d,%.2f,%.2f,%.2f,%.2f,%d",
                        pidfOn ? "ON" : "OFF", target, trial, min, max, sum / n, voltSum / n, n);
                writer.writeLine(row);
                KLog.d(TAG, () -> "event=run " + row);
            }
        }

        shooter.stop();
        writer.close();
        KLog.d(TAG, () -> "event=done file=" + writer.getPath());
        cleanupRobot();
    }
}
