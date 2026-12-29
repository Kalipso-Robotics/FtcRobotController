package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain.DriveAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryCalibrationMath.Fit;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryCalibrationMath.Move;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryCalibrationMath.Sample;
import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.OdometryCalibrationMath.Step;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.HeadingSelectorConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometryComparer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.filters.HeadingSelector;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.odometry.OctoQuadOdo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.intake.Intake;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Measures how far the gyros normally are from the pods (a, b, c), for HeadingSelector. The robot
 * drives itself. It only learns what normal looks like, so nobody has to create spikes.
 *
 * <p>Needs a clear lane of about 3 m plus the robot, and room to turn. Full battery, no balls.
 * <pre>
 *   1. Keep the robot still during init (OctoQuad calibration), press START, and leave it parked.
 *   2. HOLD RIGHT BUMPER: slow half turns, fast half turns and 1 m straights, each with its mirror,
 *      until there are MOVES_PER_STEP of each. Letting go stops the robot.
 *      When it stops by itself or drifts out of its lane, put it back, then press A. B = enough moves.
 *   3. Press A, then drive hard with the sticks: strafes, arcs, hard stops. The flywheel and intake
 *      run. B ends it. This only tests the range, it is not part of a, b, c.
 *   4. Copy the lines on the screen into HeadingSelectorConfig.
 * </pre>
 * It drives with fixed motor power and no gyro steering: with steering, a spike would make it swerve.
 *
 * <p>Files in RobotLogs: OdometryCalibration (a row per move, then the results) and OdoCompare (every
 * loop; the seq columns match). Logcat tag OdometryCalibration.
 *
 * Pattern source: DriveSysIdTuner (runs, stop, abort), CompareOdometryTest (OdometryComparer).
 */
@Config
@TeleOp(name = "OdometryCalibration", group = "Calibration")
public class OdometryCalibration extends KOpMode {

    private static final String TAG = "OdometryCalibration";

    public static double SLOW_TURN_POWER = 0.3;
    public static double FAST_TURN_POWER = 0.8;
    public static double STRAIGHT_POWER = 0.7;
    public static int MOVES_PER_STEP = 20;
    public static double MIXED_FLYWHEEL_RPS = 50;
    public static double MIXED_INTAKE_POWER = 0.7;

    private static final int PARKED_LOOPS = 1000;
    private static final double HALF_TURN_RAD = Math.PI;
    private static final double STRAIGHT_MM = 1000;
    private static final double MOVE_TIMEOUT_S = 6;
    /** A turn that travels this far, or a straight that turns this much, is stopped. */
    private static final double MAX_TURN_TRAVEL_MM = 500, MAX_STRAIGHT_TURN_RAD = Math.toRadians(20);
    /** Out of the lane: the driver puts the robot back before the next pair. */
    private static final double MAX_LANE_OFF_MM = 400, MAX_LANE_OFF_RAD = Math.toRadians(12);
    /** No good OctoQuad read for this long stops the robot. */
    private static final double STALE_MS = 150;
    private static final double STILL_MM = 1, STILL_RAD = Math.toRadians(0.3);

    private static final Step[] DRIVEN = {Step.SLOW_TURN, Step.FAST_TURN, Step.STRAIGHT};
    /** "Improves IMU stability". */
    private static final int WANT_FW_MAJOR = 3, WANT_FW_MINOR = 1;

    private DriveTrain driveTrain;
    private Intake intake;
    private Shooter shooter;
    private OdometryComparer comparer;
    private KFileWriter file;
    private final List<Move> moves = new ArrayList<>();
    private long lastSeq;
    private long lastTelemetryNanos;
    private String firmwareLine = "";

    @Override
    protected void initializeRobot() {
        super.initializeRobot();
        telemetry.addLine("KEEP ROBOT STILL: OctoQuad IMU calibrating (up to 15 s)");
        telemetry.update();

        DriveTrain.setInstanceNull();
        driveTrain = DriveTrain.getInstance(opModeUtilities);
        driveTrain.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake = new Intake(opModeUtilities);
        shooter = new Shooter(opModeUtilities);
        IMUModule.setInstanceNull();
        IMUModule imuModule = IMUModule.getInstance(opModeUtilities);
        comparer = OpModeUtilities.startOdometry(opModeUtilities, odoExecutorService, driveTrain, imuModule,
                new Position(0, 0, 0), true);
        if (comparer == null) return;

        // Safe here: the odometry thread doesn't touch the board before START.
        OctoQuad.FirmwareVersion fw = OctoQuadOdo.getInstance(opModeUtilities).getBoard().getFirmwareVersion();
        boolean current = fw.maj > WANT_FW_MAJOR || (fw.maj == WANT_FW_MAJOR && fw.min >= WANT_FW_MINOR);
        firmwareLine = String.format(Locale.US, "OctoQuad firmware %d.%d.%d  %s", fw.maj, fw.min, fw.eng,
                current ? "OK" : "TOO OLD: update to 3.1.0 before calibrating");
        try {
            file = new KFileWriter(TAG, opModeUtilities);
        } catch (RuntimeException e) {
            KLog.e(TAG, "no log file, going on without it", e);
        }
        log("# " + firmwareLine);
        log("step,seq_first,seq_last,loops,pod_turn_deg,distance_mm,octo_gap_deg,hub_gap_deg");
    }

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            initializeRobot();
            if (comparer == null) {
                telemetry.addLine("Needs OdometryConfig.USE_OCTOQUAD = true.");
                telemetry.update();
                waitForStart();
                return;
            }
            telemetry.addLine("THE ROBOT DRIVES ITSELF. Clear 3 m plus the robot, no balls inside.");
            telemetry.addLine(firmwareLine);
            telemetry.addLine("Press START and leave it parked.");
            telemetry.update();
            waitForStart();

            recordParked();
            driveAllMoves();
            driveTrain.setPower(0);

            Fit octo = OdometryCalibrationMath.fit(moves, false);
            Fit hub = OdometryCalibrationMath.fit(moves, true);
            List<String> results = describe(octo, hub);
            show(results, "A = mixed drive (flywheel and intake START). B = finish.");
            if (octo.isComplete() && waitForAOrB()) {
                results.addAll(describeMixed(driveMixed(), octo.noise));
            }
            for (String line : results) {
                log("# " + line);
                KLog.d(TAG, line);
            }
            show(results, "Done. Copy the numbers, then STOP.");
            while (opModeIsActive()) sleep(50);
        } finally {
            if (driveTrain != null) driveTrain.setPower(0);
            if (shooter != null) shooter.stop();
            if (intake != null) intake.stop();
            if (file != null) file.close();
            cleanupRobot(); // also closes the comparer's file
        }
    }

    // ============================ The moves ============================

    private void recordParked() {
        List<Sample> samples = new ArrayList<>();
        while (opModeIsActive() && samples.size() < PARKED_LOOPS) {
            Sample s = nextSample();
            if (s != null) samples.add(s);
            status("PARKED: don't touch the robot", samples.size() + " / " + PARKED_LOOPS + " loops");
        }
        if (samples.size() > 1) add(new Move(Step.PARKED, samples));
    }

    /** Always the step with the fewest moves, so a slow change (battery, warm-up) hits every step alike. */
    private void driveAllMoves() {
        OdometryComparer.P lane = comparer.getSnapshot().wheel;
        while (opModeIsActive()) {
            Step step = DRIVEN[0];
            for (Step s : DRIVEN) if (count(s) < count(step)) step = s;
            if (count(step) >= MOVES_PER_STEP) return;

            OdometryComparer.P now = comparer.getSnapshot().wheel;
            String problem = null;
            if (Math.hypot(now.x - lane.x, now.y - lane.y) > MAX_LANE_OFF_MM
                    || Math.abs(MathFunctions.angleWrapRad(now.th - lane.th)) > MAX_LANE_OFF_RAD) {
                problem = "The robot has drifted out of its lane";
            }
            // Left then right, or forward then back. Clockwise is positive.
            int first = step == Step.STRAIGHT ? 1 : -1;
            if (problem == null) problem = drive(step, first);
            if (problem == null) problem = drive(step, -first);
            if (problem != null) {
                if (!pauseUntilA(problem)) return;
                lane = comparer.getSnapshot().wheel;
            }
        }
    }

    /** One move from standstill to standstill. Null when it was recorded, else why it was thrown away. */
    private String drive(Step step, int direction) {
        String name = String.format(Locale.US, "%s %s  (%d slow, %d fast, %d straight of %d)", step,
                direction > 0 ? "+" : "-", count(Step.SLOW_TURN), count(Step.FAST_TURN), count(Step.STRAIGHT), MOVES_PER_STEP);
        List<Sample> samples = new ArrayList<>();
        String problem = standStill(name, 1000, 10_000, samples);
        if (problem != null) return problem;
        while (opModeIsActive() && !gamepad1.right_bumper) {
            status("HOLD RIGHT BUMPER TO DRIVE", name);
            Sample s = nextSample();
            samples.clear(); // someone may be moving the robot
            if (s != null) samples.add(s);
        }
        if (samples.isEmpty()) return "The OctoQuad stopped answering";

        double power = direction * (step == Step.STRAIGHT ? STRAIGHT_POWER
                : step == Step.FAST_TURN ? FAST_TURN_POWER : SLOW_TURN_POWER);
        long startNanos = System.nanoTime();
        try {
            if (step == Step.STRAIGHT) driveTrain.setPower(power);
            else driveTrain.setPower(power, -power, power, -power);

            while (true) {
                if (!opModeIsActive()) return "OpMode stopped";
                if (!gamepad1.right_bumper) return "Right bumper released";
                if ((System.nanoTime() - startNanos) / 1e9 > MOVE_TIMEOUT_S) return "Too slow: stuck, or the power is too low";
                Sample s = nextSample();
                if (s == null) return "The OctoQuad stopped answering";
                samples.add(s);
                Move soFar = new Move(step, samples);
                double turned = Math.abs(soFar.podTurn());
                if (step == Step.STRAIGHT) {
                    if (turned > MAX_STRAIGHT_TURN_RAD) return "Turned while driving straight";
                    if (soFar.distanceMm() >= STRAIGHT_MM) break;
                } else {
                    if (soFar.distanceMm() > MAX_TURN_TRAVEL_MM) return "Moved away while turning";
                    // Either sensor ends it: with a dead pod the pods alone would let it spin until the timeout.
                    if (Math.max(turned, Math.abs(soFar.gap(false) + soFar.podTurn())) >= HALF_TURN_RAD) break;
                }
                status(name, "let go of RIGHT BUMPER to stop");
            }
        } finally {
            driveTrain.setPower(0);
        }
        problem = standStill(name, 300, 3000, samples);
        if (problem != null) return problem;
        add(new Move(step, samples));
        return null;
    }

    /** Collects samples until the pods have been still this long. Null when they were, else the problem. */
    private String standStill(String name, double stillMs, double timeoutMs, List<Sample> samples) {
        long startNanos = System.nanoTime(), stillSince = startNanos;
        Sample still = null;
        while (opModeIsActive()) {
            Sample s = nextSample();
            if (s == null) return "The OctoQuad stopped answering";
            samples.add(s);
            long now = System.nanoTime();
            if (still == null || HeadingSelector.podDistance(still.pods, s.pods) > STILL_MM
                    || Math.abs(HeadingSelector.podTurn(still.pods, s.pods)) > STILL_RAD) {
                still = s;
                stillSince = now;
            }
            if ((now - stillSince) / 1e6 >= stillMs) return null;
            if ((now - startNanos) / 1e6 > timeoutMs) return "The robot doesn't stand still";
            status(name, "standing still");
        }
        return "OpMode stopped";
    }

    /** The driver drives hard with the flywheel and intake on. Not used for a, b, c. */
    private Move driveMixed() {
        DriveAction driveAction = new DriveAction(driveTrain);
        List<Sample> samples = new ArrayList<>();
        intake.run(MIXED_INTAKE_POWER);
        gamepad1.bWasPressed(); // forget an old press
        while (opModeIsActive() && !gamepad1.bWasPressed()) {
            opModeUtilities.clearBulkCache();
            SharedData.refreshVoltage(hardwareMap);
            shooter.goToRPS(MIXED_FLYWHEEL_RPS);
            intake.update();
            driveAction.move(gamepad1);
            Sample s = nextSample();
            if (s == null) driveTrain.setPower(0);
            else samples.add(s);
            status("MIXED DRIVE: strafes, arcs, hard stops. B = done", samples.size() + " loops");
        }
        driveTrain.setPower(0);
        shooter.stop();
        intake.stop();
        Move move = new Move(Step.MIXED, samples);
        if (samples.size() > 1) add(move);
        return move;
    }

    /** The next good odometry loop, or null when there is none for STALE_MS. */
    private Sample nextSample() {
        long startNanos = System.nanoTime();
        while (opModeIsActive() && (System.nanoTime() - startNanos) / 1e6 < STALE_MS) {
            OdometryComparer.Snapshot s = comparer.getSnapshot();
            if (s.seq != lastSeq) {
                lastSeq = s.seq;
                if (s.boardValid) {
                    return new Sample(new RawSensors.PodCounts(s.seq, s.tNanos, true, s.rawX, s.rawY, s.rawX2),
                            s.hubValid ? RawSensors.HubImu.of(s.seq, s.tNanos, s.hubYaw, s.hubW) : RawSensors.HubImu.EMPTY,
                            s.headOcto);
                }
            }
            sleep(1);
        }
        return null;
    }

    private void add(Move m) {
        moves.add(m);
        List<Sample> s = m.samples;
        log(String.format(Locale.US, "%s,%d,%d,%d,%.3f,%.1f,%.4f,%.4f", m.step, s.get(0).pods.seq,
                s.get(s.size() - 1).pods.seq, s.size(), Math.toDegrees(m.podTurn()), m.distanceMm(),
                Math.toDegrees(m.gap(false)), Math.toDegrees(m.gap(true))));
    }

    private int count(Step step) {
        int n = 0;
        for (Move m : moves) if (m.step == step) n++;
        return n;
    }

    // ============================ Results ============================

    private static List<String> describe(Fit octo, Fit hub) {
        List<String> out = new ArrayList<>();
        if (!octo.isComplete()) {
            out.add("NOT ENOUGH MOVES for a, b, c.");
            return out;
        }
        // The calibration error comes first: a, b, c only mean something without it.
        if (octo.turnError.isReal()) {
            out.add(String.format(Locale.US, "Gap grows %.2f%% with turning. TRACK_WIDTH_MM %.2f -> %.2f would fix it",
                    octo.turnError.slope * 100, OctoConfig.TRACK_WIDTH_MM, octo.correctedTrackWidthMm()));
        }
        if (octo.driveError.isReal()) {
            out.add(String.format(Locale.US, "Gap grows %.2f deg per m. COUNTS_PER_MM_X2 %.3f -> %.3f would fix it",
                    Math.toDegrees(octo.driveError.slope) * 1000, OctoConfig.COUNTS_PER_MM_X2, octo.correctedCountsPerMmX2()));
        }
        if (octo.turnError.isReal() || octo.driveError.isReal()) {
            out.add("^ check that with CalibrateOdometryPods, fix it, then run this again");
        }
        out.add(paste("OCTO", octo.noise));
        out.add(String.format(Locale.US, "B slow %.4f, fast %.4f%s", octo.bSlow, octo.bFast,
                octo.bValuesMatch() ? "" : "  DON'T MATCH: look at the moves"));
        if (hub.isComplete()) {
            out.add(paste("HUB", hub.noise));
        } else {
            out.add("Hub IMU: not enough good data");
        }
        return out;
    }

    private static String paste(String name, HeadingSelector.Noise n) {
        return String.format(Locale.US, "%s_A_DEG = %.3f  %s_B = %.5f  %s_C_DEG_PER_MM = %.6f",
                name, Math.toDegrees(n.a), name, n.b, name, Math.toDegrees(n.c));
    }

    private List<String> describeMixed(Move mixed, HeadingSelector.Noise octo) {
        List<String> out = new ArrayList<>();
        out.add(String.format(Locale.US, "Hub delay %.0f ms", OdometryCalibrationMath.hubDelayMs(moves)));
        // OctoQuad then pods, the way it will first be used.
        HeadingSelector.Limits limits = new HeadingSelector.Limits(HeadingSelectorConfig.K, octo, octo, false);
        OdometryCalibrationMath.Replay r = OdometryCalibrationMath.replay(mixed.samples, limits);
        out.add(String.format(Locale.US, "Mixed drive: %d of %d loops out of range at K = %.1f. Largest needs K = %.1f",
                r.outOfRange, r.loops, limits.k, r.largestK));
        for (double spreadMs : new double[]{0, 100}) {
            StringBuilder line = new StringBuilder(spreadMs == 0 ? "Fake sudden spikes caught:" : "Fake 100 ms spikes caught:");
            for (double deg : new double[]{3, 6, 12}) {
                OdometryCalibrationMath.SpikeTest t = OdometryCalibrationMath.testSpike(mixed.samples, limits, deg, spreadMs);
                line.append(String.format(Locale.US, "  %.0f deg %d/%d", deg, t.caught, t.tried));
            }
            out.add(line.toString());
        }
        return out;
    }

    // ============================ Screen ============================

    /** True for A, false for B or stop. The robot can be moved by hand meanwhile. */
    private boolean pauseUntilA(String problem) {
        KLog.d(TAG, () -> "event=pause reason=" + problem);
        log("# paused: " + problem);
        List<String> lines = new ArrayList<>();
        lines.add("STOPPED: " + problem);
        lines.add("Put the robot back at the start of its lane.");
        show(lines, "A = go on. B = enough moves, work out the result.");
        return waitForAOrB();
    }

    private boolean waitForAOrB() {
        gamepad1.aWasPressed(); // forget old presses
        gamepad1.bWasPressed();
        while (opModeIsActive()) {
            if (gamepad1.aWasPressed()) return true;
            if (gamepad1.bWasPressed()) return false;
            sleep(20);
        }
        return false;
    }

    private void show(List<String> lines, String prompt) {
        for (String line : lines) telemetry.addLine(line);
        telemetry.addLine(prompt);
        telemetry.update();
    }

    /** Five times a second at most: sending telemetry every loop would miss odometry loops. */
    private void status(String title, String detail) {
        long now = System.nanoTime();
        if (now - lastTelemetryNanos < 200_000_000L) return;
        lastTelemetryNanos = now;
        telemetry.addLine(title);
        telemetry.addLine(detail);
        telemetry.update();
    }

    private void log(String line) {
        if (file != null) file.writeLine(line);
    }
}
