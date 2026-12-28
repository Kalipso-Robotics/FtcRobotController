package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationFlow.Button;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OdometryConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.PurePursuitAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Odometry check over repeated 24 in back-and-forth routes (forward, strafe, turn in place, box), plus
 * SLAM: hits a field wall with the front, then the left side, and grades each contact automatically.
 * Each leg is driven by PurePursuitAction to where odometry thinks the mark is; the robot then stops
 * (motors FLOAT), the operator pushes it onto the taped mark and presses A, and the pose is graded.
 * All rules live in OdometryPathFlow (desk-tested). CSV: one row per mark.
 * SUPERVISED: the robot drives itself. B or Y stops a leg; stopping the OpMode stops everything.
 */
@TeleOp(name = "Odometry Path Test", group = "Calibration")
public class OdometryPathTest extends LinearOpMode {

    /** A leg that hasn't settled by now is stopped and handed to the operator. */
    static final double LEG_TIMEOUT_S = 8;
    /**
     * A leg also ends when the robot has settled near the target. PurePursuitAction alone waits for
     * heading within 1 deg, and on 2026-12-19 a strafe sat 51 mm / 1.2 deg off for 6 s until the timeout.
     */
    static final double ARRIVE_MM = 30, ARRIVE_DEG = 2, SETTLE_S = 0.25;
    /** Still this long since the leg started, but not arrived: stalled (logged STALL, end-only chains on). */
    static final double STALL_S = 1.0;
    /**
     * Static strafe power on the leg target's lateral PID. The trace showed strafing doesn't move at
     * 0.13-0.16 power but does at 0.25+ (forward creeps fine, so only pidY gets it). With P = 1/350:
     * 0.25 at 51 mm, under ~0.16 inside ~20 mm, so it won't hunt across the target.
     */
    static final double STRAFE_STATIC = 0.10;
    /**
     * Look-ahead for every leg. PurePursuitAction prepends the start pose and, at its default 75 mm,
     * skips any waypoint already inside the radius: a 50 mm SLAM back-off "finished" on its second loop
     * without moving. A leg is only start + target, so long legs follow the same point either way.
     */
    static final double LOOKAHEAD_MM = 15;
    /** Trace rows while not driving (every loop while driving). */
    static final double IDLE_TRACE_PERIOD_S = 0.2;
    static final String TRACE_HEADER = "t_s,loop_ms,state,mark,leg,leg_s,ok,still,field_x_mm,field_y_mm,field_hdg_deg,"
            + "rel_x_mm,rel_y_mm,rel_hdg_deg,tgt_x_mm,tgt_y_mm,tgt_hdg_deg,dist_to_tgt_mm,vx_mm_s,vy_mm_s,"
            + "turn_deg_s,p_fl,p_fr,p_bl,p_br,odo_path_mm,event";

    @Override
    public void runOpMode() {
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        if (!OdometryConfig.USE_OCTOQUAD) { // the pose-OK check and stillness gate read the OctoQuad slots
            telemetry.addLine("OdometryConfig.USE_OCTOQUAD is false:");
            telemetry.addLine("this tool needs the OctoQuad producer.");
            telemetry.update();
            waitForStart();
            return;
        }
        OpModeUtilities opModeUtilities = new OpModeUtilities(hardwareMap, this, telemetry);
        OdometryPathFlow flow = new OdometryPathFlow();
        DriveTrain.setInstanceNull();
        DriveTrain driveTrain = DriveTrain.getInstance(opModeUtilities);
        PurePursuitAction leg = null;
        int legId = -1;
        ElapsedTime legTimer = new ElapsedTime(), stillTimer = new ElapsedTime();
        boolean wasStill = false;
        ExecutorService exec = Executors.newSingleThreadExecutor();
        KFileWriter log = null, trace = null;
        ElapsedTime clock = new ElapsedTime();
        double lastTraceS = -1, lastLoopS = 0;
        try {
            telemetry.addLine("KEEP ROBOT STILL: odometry starting");
            telemetry.update();
            OpModeUtilities.startOdometry(opModeUtilities, exec, driveTrain, null, new Position(0, 0, 0));
            setZeroPower(driveTrain, DcMotor.ZeroPowerBehavior.FLOAT); // easy to push until a leg drives

            log = new KFileWriter("OdometryPathTest", opModeUtilities);
            log.writeLine(String.format(Locale.US, "# cpmX %.3f cpmX2 %.3f cpmY %.3f scalar %.4f tcp %.1f/%.1f",
                    OctoConfig.COUNTS_PER_MM_X, OctoConfig.COUNTS_PER_MM_X2,
                    OctoConfig.COUNTS_PER_MM_Y, OctoConfig.IMU_HEADING_SCALAR,
                    OctoConfig.TCP_OFFSET_MM_X, OctoConfig.TCP_OFFSET_MM_Y));
            log.writeLine(OdometryPathFlow.LOG_HEADER);
            trace = new KFileWriter("OdometryPathTrace", opModeUtilities);
            trace.writeLine(TRACE_HEADER);

            while (opModeInInit()) {
                telemetry.addLine("ODOMETRY PATH TEST");
                telemetry.addLine("Keep still, press START.");
                telemetry.update();
            }

            clock.reset();
            while (opModeIsActive()) {
                String event = "";
                Position p = SharedData.getOdometryWheelIMUPosition();
                RawSensors.OctoLocalizer loc = SharedData.getOctoLocalizer();
                RawSensors.OctoImu imu = SharedData.getOctoImu();
                boolean ok = p != null && loc.valid && imu.valid; // board CRC ok + RUNNING
                boolean still = Math.hypot(loc.vxMmS, loc.vyMmS) < OdometryPathFlow.STILL_MM_S
                        && Math.abs(imu.turnRateRadS) < CalibrationMath.STILL_RAD_S;
                if (ok) flow.onPose(p.getX(), p.getY(), p.getTheta(), true, still);
                else flow.onPose(0, 0, 0, false, false);

                if (gamepad1.dpadUpWasPressed()) flow.onButton(Button.UP);
                if (gamepad1.dpadDownWasPressed()) flow.onButton(Button.DOWN);
                if (gamepad1.dpadLeftWasPressed()) flow.onButton(Button.LEFT);
                if (gamepad1.dpadRightWasPressed()) flow.onButton(Button.RIGHT);
                if (gamepad1.yWasPressed()) flow.onButton(Button.Y);
                if (gamepad1.bWasPressed()) flow.onButton(Button.B);
                if (gamepad1.aWasPressed()) flow.onButton(Button.A);

                if (flow.state() == OdometryPathFlow.State.DRIVING) {
                    if (leg == null || legId != flow.legId()) { // new leg (or re-drive): fresh path from here
                        leg = new PurePursuitAction(driveTrain);
                        leg.setName("pathTestLeg" + flow.legId());
                        leg.setLookAheadRadius(LOOKAHEAD_MM);
                        double[] w = flow.driveTarget();
                        Position target = new Position(w[0], w[1], Math.toRadians(w[2]),
                                PurePursuitAction.P_XY, PurePursuitAction.P_ANGLE); // = addPosition defaults
                        target.getPidY().setS(STRAFE_STATIC); // lateral (robot frame) only
                        leg.addPosition(target);
                        legId = flow.legId();
                        legTimer.reset();
                        wasStill = false; // stillness counts from the leg start
                        setZeroPower(driveTrain, DcMotor.ZeroPowerBehavior.BRAKE);
                        event = String.format(Locale.US, "LEG_START %d mark %d", legId, flow.cur() + 1);
                    }
                    leg.updateCheckDone();
                    if (still && !wasStill) stillTimer.reset();
                    wasStill = still;
                    double stillS = still ? stillTimer.seconds() : 0;
                    double[] w = flow.driveTarget();
                    boolean near = ok && Math.hypot(w[0] - p.getX(), w[1] - p.getY()) <= ARRIVE_MM
                            && Math.abs(MathFunctions.angleWrapDeg(w[2] - Math.toDegrees(p.getTheta()))) <= ARRIVE_DEG;
                    boolean ppDone = leg.getIsDone();
                    boolean settled = near && stillS >= SETTLE_S;
                    boolean stalled = !near && stillS >= STALL_S;
                    boolean timedOut = legTimer.seconds() > LEG_TIMEOUT_S;
                    if (ppDone || settled || stalled || timedOut) {
                        driveTrain.setPower(0);
                        leg = null;
                        boolean arrived = ppDone || settled;
                        flow.onDriveDone(timedOut && !arrived && !stalled, stalled && !arrived);
                        event += (ppDone ? " LEG_DONE " : settled ? " LEG_SETTLED " : stalled ? " LEG_STALL " : " LEG_TIMEOUT ")
                                + String.format(Locale.US, "%.2fs", legTimer.seconds());
                        // chained into the next leg: stay on BRAKE; only an operator stop floats the wheels
                        if (flow.state() != OdometryPathFlow.State.DRIVING) {
                            setZeroPower(driveTrain, DcMotor.ZeroPowerBehavior.FLOAT);
                        }
                    }
                } else if (leg != null) { // stopped by the operator
                    driveTrain.setPower(0);
                    setZeroPower(driveTrain, DcMotor.ZeroPowerBehavior.FLOAT);
                    leg = null;
                    event += " LEG_STOPPED";
                }

                double t = clock.seconds();
                double loopMs = (t - lastLoopS) * 1000; // compare driving vs idle: logging must not slow the loop
                lastLoopS = t;
                boolean driving = flow.state() == OdometryPathFlow.State.DRIVING;
                if (driving || !event.isEmpty() || t - lastTraceS >= IDLE_TRACE_PERIOD_S) {
                    lastTraceS = t;
                    trace.writeLine(traceRow(t, loopMs, flow, driving ? legTimer.seconds() : 0, ok, still, p, loc, imu,
                            driveTrain, event.trim()));
                }

                for (OdometryPathFlow.Summary sm : flow.drainSummaries()) appendSummary(opModeUtilities, sm);

                List<String> rows = flow.drainLog();
                if (!rows.isEmpty()) {
                    for (String row : rows) log.writeLine(row);
                    flush(log);
                    flush(trace); // keep the trace in step with the result rows
                }
                for (String line : flow.screen()) telemetry.addLine(line);
                telemetry.update();
            }
        } finally {
            driveTrain.setPower(0);
            exec.shutdownNow();
            if (log != null) {
                for (String row : flow.drainLog()) log.writeLine(row);
                log.close();
            }
            if (trace != null) trace.close();
        }
    }

    /**
     * One line per finished run, appended to RobotLogs/OdometryPathSummary.csv (never rotated), with the
     * constants in use, so % error can be tracked across runs and across constant changes.
     */
    public static void appendSummary(OpModeUtilities u, OdometryPathFlow.Summary sm) {
        File dir = new File(u.getHardwareMap().appContext.getExternalFilesDir(null), "RobotLogs");
        File file = new File(dir, "OdometryPathSummary.csv");
        boolean fresh = !file.exists();
        try (BufferedWriter w = new BufferedWriter(new FileWriter(file, true))) {
            if (fresh) {
                w.write("time," + OdometryPathFlow.Summary.CSV_HEADER + ",cpmX,cpmX2,cpmY,scalar,tcpX,tcpY");
                w.newLine();
            }
            w.write(new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date()) + "," + sm.csv()
                    + String.format(Locale.US, ",%.3f,%.3f,%.3f,%.4f,%.1f,%.1f",
                    OctoConfig.COUNTS_PER_MM_X, OctoConfig.COUNTS_PER_MM_X2, OctoConfig.COUNTS_PER_MM_Y,
                    OctoConfig.IMU_HEADING_SCALAR, OctoConfig.TCP_OFFSET_MM_X, OctoConfig.TCP_OFFSET_MM_Y));
            w.newLine();
        } catch (IOException e) {
            KLog.e("OdometryPathTest", "summary append failed", e); // the run CSV still has the SUMMARY row
        }
    }

    private static String traceRow(double t, double loopMs, OdometryPathFlow flow, double legS, boolean ok, boolean still,
                                   Position p, RawSensors.OctoLocalizer loc, RawSensors.OctoImu imu,
                                   DriveTrain d, String event) {
        double[] rel = flow.relPose();
        boolean driving = flow.state() == OdometryPathFlow.State.DRIVING;
        double[] tgt = driving ? flow.driveTarget() : null;
        double dist = (tgt != null && p != null) ? Math.hypot(tgt[0] - p.getX(), tgt[1] - p.getY()) : Double.NaN;
        return String.format(Locale.US, "%.3f,%.1f,%s,%d,%d,%.2f,%b,%b,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%d,%d,%.1f,%.2f,%.2f,%.2f,%.2f,%.1f,%s",
                t, loopMs, flow.state(), flow.cur() + 1, flow.legId(), legS, ok, still,
                f1(p == null ? Double.NaN : p.getX()), f1(p == null ? Double.NaN : p.getY()),
                f1(p == null ? Double.NaN : Math.toDegrees(p.getTheta())),
                f1(rel == null ? Double.NaN : rel[0]), f1(rel == null ? Double.NaN : rel[1]), f1(rel == null ? Double.NaN : rel[2]),
                f1(tgt == null ? Double.NaN : tgt[0]), f1(tgt == null ? Double.NaN : tgt[1]), f1(tgt == null ? Double.NaN : tgt[2]),
                f1(dist), loc.vxMmS, loc.vyMmS, Math.toDegrees(imu.turnRateRadS),
                d.getfLeftPower(), d.getfRightPower(), d.getbLeftPower(), d.getbRightPower(), flow.odoPathMm(),
                event.replace(',', ';'));
    }

    /** One decimal, or empty for NaN (blank cell, not "NaN"). */
    private static String f1(double v) { return Double.isNaN(v) ? "" : String.format(Locale.US, "%.1f", v); }

    private static void setZeroPower(DriveTrain d, DcMotor.ZeroPowerBehavior b) {
        d.getfLeft().setZeroPowerBehavior(b);
        d.getfRight().setZeroPowerBehavior(b);
        d.getbLeft().setZeroPowerBehavior(b);
        d.getbRight().setZeroPowerBehavior(b);
    }

    private static void flush(KFileWriter log) {
        try {
            log.flush();
        } catch (IOException e) {
            KLog.e("OdometryPathTest", "log flush failed", e);
        }
    }
}
