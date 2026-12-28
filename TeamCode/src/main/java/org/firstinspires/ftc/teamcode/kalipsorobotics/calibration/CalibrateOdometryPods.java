package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationFlow.Button;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OdometryConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.OctoImu;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.OctoLocalizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.PodCounts;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.io.IOException;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Spec 006: hand-driven calibration of COUNTS_PER_MM_X/X2/Y, IMU_HEADING_SCALAR and TRACK_WIDTH_MM.
 * Thin wiring only: SharedData raw slots in (spec 004/005), edge-detected gamepad1 buttons in,
 * telemetry and a CSV log out. All rules live in CalibrationFlow / CalibrationMath (desk-tested).
 * No motors are touched (no DriveTrain): push and spin the robot by hand. Never writes OctoConfig
 * or the board; the summary lines are pasted into OctoConfig by a person.
 */
@TeleOp(name = "Calibrate Odometry Pods", group = "Calibration")
public class CalibrateOdometryPods extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        if (!OdometryConfig.USE_OCTOQUAD) {
            telemetry.addLine("OdometryConfig.USE_OCTOQUAD is false:");
            telemetry.addLine("this tool needs the OctoQuad producer.");
            telemetry.update();
            waitForStart();
            return;
        }

        OpModeUtilities opModeUtilities = new OpModeUtilities(hardwareMap, this, telemetry);
        CalibrationFlow flow = CalibrationFlow.fromOctoConfig();
        ExecutorService exec = Executors.newSingleThreadExecutor();
        KFileWriter log = null;
        try {
            telemetry.addLine("KEEP ROBOT STILL: OctoQuad IMU calibrating (up to 15 s)");
            telemetry.update();
            // The only hardware access: the shared producer (spec 005). Fresh instance at a zero pose;
            // the OctoQuad path needs no DriveTrain, and the hub IMU is unread (only OpModes that opt into the spec 008 comparison read it).
            OpModeUtilities.startOdometry(opModeUtilities, exec, null, null, new Position(0, 0, 0));

            log = new KFileWriter("CalibrateOdometryPods", opModeUtilities);
            log.writeLine(String.format(Locale.US, "# current: cpmX %.3f cpmX2 %.3f cpmY %.3f scalar %.4f track %.2f",
                    OctoConfig.COUNTS_PER_MM_X, OctoConfig.COUNTS_PER_MM_X2, OctoConfig.COUNTS_PER_MM_Y,
                    OctoConfig.IMU_HEADING_SCALAR, OctoConfig.TRACK_WIDTH_MM));
            log.writeLine(CalibrationFlow.LOG_HEADER);

            while (opModeInInit()) {
                telemetry.addLine("CALIBRATE ODOMETRY PODS");
                telemetry.addLine("IMU calibrated. Keep still, press START.");
                telemetry.addLine("(sensor data starts after START)");
                telemetry.update();
            }

            while (opModeIsActive()) {
                readSample(flow);
                pressButtons(flow);
                List<String> rows = flow.drainLog();
                if (!rows.isEmpty()) {
                    for (String row : rows) log.writeLine(row);
                    flush(log); // one chance: every trial reaches the file as it happens
                }
                for (String line : CalibrationScreen.render(flow)) telemetry.addLine(line);
                telemetry.update();
            }
        } finally {
            exec.shutdownNow(); // no producer thread left to become a second writer in the next OpMode
            if (log != null) {
                for (String row : flow.drainLog()) log.writeLine(row);
                log.writeLine("# SUMMARY");
                for (String s : flow.summaryLines(flow.today())) log.writeLine(s);
                log.writeLine("# signs: " + (flow.signs().anyReversed() ? "REVERSED " + flow.signs().blame()
                        : flow.signs().allSeen() ? "all OK" : "not all checked"));
                log.close();
            }
        }
    }

    /** Pods and IMU from the same board read: re-read until their seq match (spec 004 rule). */
    private static void readSample(CalibrationFlow flow) {
        for (int i = 0; i < 3; i++) {
            PodCounts p = SharedData.getPodCounts();
            OctoImu imu = SharedData.getOctoImu();
            OctoLocalizer loc = SharedData.getOctoLocalizer(); // flow checks its seq too (FLIP only)
            if (p.seq == imu.seq && loc.seq == p.seq) {
                flow.onSample(p, imu, loc, p.tNanos);
                return;
            }
        }
    }

    /** Every *WasPressed() is read every loop so the SDK's edge state stays current (FR-006). */
    private void pressButtons(CalibrationFlow flow) {
        boolean a = gamepad1.aWasPressed(), b = gamepad1.bWasPressed(), y = gamepad1.yWasPressed();
        boolean up = gamepad1.dpadUpWasPressed(), down = gamepad1.dpadDownWasPressed();
        boolean left = gamepad1.dpadLeftWasPressed(), right = gamepad1.dpadRightWasPressed();
        if (up) flow.onButton(Button.UP);
        if (down) flow.onButton(Button.DOWN);
        if (left) flow.onButton(Button.LEFT);
        if (right) flow.onButton(Button.RIGHT);
        if (y) flow.onButton(Button.Y);
        if (b) flow.onButton(Button.B);
        if (a) flow.onButton(Button.A);
    }

    private static void flush(KFileWriter log) {
        try {
            log.flush();
        } catch (IOException e) {
            KLog.e("CalibrateOdometryPods", "log flush failed", e);
        }
    }
}
