package org.firstinspires.ftc.teamcode.kalipsorobotics.test.octoquad;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.odometry.OctoQuadOdo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Ground-truth IMU_HEADING_SCALAR, TCP_OFFSET_MM_X/Y and TRACK_WIDTH_MM from hand spins. This is
 * the companion to OctoGroundTruthCpm: run that first and paste its counts/mm, because every
 * offset here is (mm rolled) / (radians turned) and the mm come from COUNTS_PER_MM_*.
 *
 * Rebuilt from the OctoQuad docs, not from OctoTune / OctoConfig.spinGeometry:
 *
 *   FRAME (Localizer Quickstart Guide, "Absolute Coordinate System"): +X out the front, +Y out
 *   the LEFT side, counter-clockwise positive. Everything here is in that board frame, which is
 *   also the frame OctoConfig's TCP_OFFSET_* are in.
 *
 *   HEADING SCALAR (official HeadingScalarCalibrator.java): scalar 1.0 on the board, reset and
 *   calibrate the IMU, let it settle 10 s still, rotate N turns against a wall,
 *   scalar = 2*pi*N / unwrapped heading. Because the board runs at exactly 1.0 here, the answer
 *   is absolute: no folding in a previous seed.
 *
 *   TCP OFFSET (Quickstart, "Localizer TCP Offset"): the vector FROM the mathematical TCP (where
 *   lines through the X and Y pods along their roll directions cross) TO the robot centre. With
 *   the X pod at lateral position yX and the Y pod at fore/aft position xY (robot centre at the
 *   origin), the mathematical TCP is (xY, yX), so
 *       TCP_OFFSET_MM_X = -xY        TCP_OFFSET_MM_Y = -yX
 *
 *   POD POSITIONS FROM A SPIN: rotating by theta (CCW+) about a pivot, a point at (px, py) moves
 *   theta * (-py, px). An X pod rolls only along X, so it reads -py * theta; the Y pod reads
 *   +px * theta. So  yX = -mmX / theta,  xY = mmY / theta. theta comes from the TURN COUNT
 *   (exact); the IMU only says which way it went.
 *
 *   WHAT A HAND SPIN CAN AND CANNOT SEE: positions come out relative to the PIVOT, not the robot
 *   centre. Track width = yX2 - yX is the same wherever you pivot, so it is solid. TCP_Y is
 *   reported as track/2, which assumes the robot centre is midway between the parallel pods
 *   (true on this drivetrain per CAD, 76.0 mm each side); the raw spin value is shown beside it.
 *   TCP_X has no second perpendicular pod to cancel the pivot, so it is only as good as how
 *   close to the centre you spun. The Quickstart says TCP does not need to be exact.
 *
 * PROCEDURE (by hand, nothing drives a motor):
 *   0. START, then keep the robot COMPLETELY still through IMU calibration and the 10 s settle.
 *   1. Robot square against a wall. B to zero.
 *   2. Spin exactly SPIN_ROTATIONS full turns in place, back square against the same wall.
 *   3. A to record. Do at least one CW and one CCW: the scalar pasted is the average of the
 *      two directions, which cancels any one-sided bias in how the turns were done.
 *
 * BUTTONS:  A record   B zero   Y undo last trial
 */
@TeleOp(name = "Octo Ground Truth Spin", group = "Tune")
public class OctoGroundTruthSpin extends LinearOpMode {

    private static final int TURNS = OctoConfig.SPIN_ROTATIONS;
    /** Official calibrator waits 10 s still after RUNNING before the spin. */
    private static final double SETTLE_S = 10.0;
    /** CAD puts the parallel pods 152 mm apart. Outside this, pod signs and IMU disagree. */
    private static final double MIN_TRACK_MM = 100, MAX_TRACK_MM = 250;
    /** Heading off the turn count by more than this = a miscounted turn, not an IMU error. */
    private static final double MAX_TURN_ERROR_PCT = 5.0;
    /** One loop moving more than this means the unwrap cannot be trusted (official threshold). */
    private static final double MAX_STEP_RAD = Math.PI / 2;
    private static final double WARN_SPEC_PCT = 3.0;

    private final OctoQuad.LocalizerDataBlock loc = new OctoQuad.LocalizerDataBlock();
    private final OctoQuad.EncoderDataBlock enc = new OctoQuad.EncoderDataBlock();
    private final List<double[]> trials = new ArrayList<>(); // {scalar, sign, tcpX, tcpYSpin, track, pivotOffMid}
    private final List<String> results = new ArrayList<>();

    private int absX, absX2, absY, zeroX, zeroX2, zeroY;
    private double unwrappedRad, lastRad;
    private boolean seeded, jumped;
    private int badReads;
    private boolean lastReadValid, haveData;
    private final ElapsedTime clock = new ElapsedTime();
    private KFileWriter csv;

    @Override
    public void runOpMode() {
        // This resets the localizer at scalar 1.0 / TCP 0. A reused OctoQuadOdo (e.g. TeleOpRed's
        // getInstance with no start pose) never re-runs apply()+calibrate, so force a fresh one.
        OctoQuadOdo.setInstanceNull();
        OctoQuad q = hardwareMap.get(OctoQuad.class, OctoConfig.HARDWARE_NAME);
        configure(q);

        csv = new KFileWriter("OctoGroundTruthSpin", new OpModeUtilities(hardwareMap, this, telemetry));
        csv.writeLine(String.format(Locale.US,
                "# turns=%d boardScalar=1.0 cpmX=%.5f cpmX2=%.5f cpmY=%.5f spec=%.5f invX=%b invY=%b invX2=%b",
                TURNS, OctoConfig.COUNTS_PER_MM_X, OctoConfig.COUNTS_PER_MM_X2, OctoConfig.COUNTS_PER_MM_Y,
                OctoGroundTruthCpm.SPEC_CPM, OctoConfig.INVERT_X, OctoConfig.INVERT_Y, OctoConfig.INVERT_X2));
        csv.writeLine("dir,unwrapped_deg,rawX,rawX2,rawY,scalar,tcpX,tcpYSpin,track,pivotOffMid");
        csv.writeLine("# per-loop samples: S,t_s,rawX,rawX2,rawY,heading_rad,unwrapped_deg,valid  (raw = since last zero)");

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.addLine("OCTO GROUND TRUTH SPIN: heading scalar, TCP offsets, track width.");
        telemetry.addLine("Run OctoGroundTruthCpm first and paste its counts/mm.");
        telemetry.addLine("After START keep the robot STILL until it says SPIN.");
        telemetry.update();
        waitForStart();

        try {
            if (!calibrate(q)) return;
            while (opModeIsActive()) {
                read(q);
                csv.writeLine(String.format(Locale.US, "S,%.3f,%d,%d,%d,%.5f,%.2f,%b",
                        clock.seconds(), rawX(), rawX2(), rawY(), (double) loc.heading_rad,
                        Math.toDegrees(unwrappedRad), lastReadValid));
                if (gamepad1.bWasPressed()) { zero(); csv.writeLine("# ZERO"); }
                if (gamepad1.yWasPressed()) undo();
                String block = blockReason();
                if (gamepad1.aWasPressed() && block == null) record();
                render(block);
            }
        } finally {
            csv.close();
        }
    }

    /**
     * Wiring from OctoConfig (ports, directions); everything the heading depends on set here.
     * Scalar 1.0 so the measurement is absolute. Pose parameters are zero/spec: nothing here
     * reads the pose. runOpMode drops the OctoQuadOdo singleton so the next OpMode re-runs
     * OctoConfig.apply() + calibrateImu(); a reused instance would keep these values.
     */
    private void configure(OctoQuad q) {
        q.setChannelBankConfig(OctoQuad.ChannelBankConfig.ALL_QUADRATURE);
        q.setI2cRecoveryMode(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);
        OctoConfig.setEncoderDirection(q, OctoConfig.CH_X, OctoConfig.INVERT_X);
        OctoConfig.setEncoderDirection(q, OctoConfig.CH_Y, OctoConfig.INVERT_Y);
        OctoConfig.setEncoderDirection(q, OctoConfig.CH_X2, OctoConfig.INVERT_X2);
        q.setLocalizerPortX(OctoConfig.CH_X);
        q.setLocalizerPortY(OctoConfig.CH_Y);
        q.setLocalizerCountsPerMM_X((float) OctoGroundTruthCpm.SPEC_CPM);
        q.setLocalizerCountsPerMM_Y((float) OctoGroundTruthCpm.SPEC_CPM);
        q.setLocalizerTcpOffsetMM_X(0f);
        q.setLocalizerTcpOffsetMM_Y(0f);
        q.setLocalizerImuHeadingScalar(1.0f);
        q.setLocalizerVelocityIntervalMS(25);
    }

    private boolean calibrate(OctoQuad q) {
        // Shared helper: resets, ignores the stale RUNNING the board reports for a few ms after a
        // reset, needs consecutive RUNNING polls, times out, catches FAULT_NO_IMU.
        if (!OctoConfig.calibrateImu(q, this)) {
            csv.writeLine("# ABORT IMU calibration failed: " + q.getLocalizerStatus());
            sleep(4000);
            return false;
        }
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < SETTLE_S) {
            telemetry.addData("KEEP STILL: settling", "%.0f s", SETTLE_S - t.seconds());
            telemetry.update();
            sleep(50);
        }
        return opModeIsActive();
    }

    private void read(OctoQuad q) {
        q.readLocalizerDataAndAllEncoderData(loc, enc);
        lastReadValid = loc.isDataValid() && enc.isDataValid();
        if (!lastReadValid) { badReads++; return; }
        absX = enc.positions[OctoConfig.CH_X];
        absX2 = enc.positions[OctoConfig.CH_X2];
        absY = enc.positions[OctoConfig.CH_Y];
        double h = loc.heading_rad;
        if (seeded) {
            double step = MathFunctions.angleWrapRad(h - lastRad);
            if (Math.abs(step) > MAX_STEP_RAD) jumped = true;
            unwrappedRad += step;
        }
        lastRad = h;
        seeded = true;
        // Software zero only lands on a real frame; a bad first read would zero at 0.
        if (!haveData) { haveData = true; zero(); }
    }

    private int rawX()  { return absX - zeroX; }
    private int rawX2() { return absX2 - zeroX2; }
    private int rawY()  { return absY - zeroY; }

    private void zero() {
        zeroX = absX; zeroX2 = absX2; zeroY = absY;
        unwrappedRad = 0;
        jumped = false;
    }

    /** Official HeadingScalarCalibrator: true rotation / what the IMU reported (at scalar 1.0). */
    static double headingScalar(int turns, double unwrappedRad) {
        return turns * 2 * Math.PI / Math.abs(unwrappedRad);
    }

    /**
     * Board frame, x fwd / y LEFT / CCW+. thetaRad is the TRUE signed rotation (turn count).
     * Returns {TCP_OFFSET_MM_X, TCP_OFFSET_MM_Y from the spin, TRACK_WIDTH_MM, pivot offset}:
     * pivot offset is where the X pods' midpoint sat relative to the pivot, +left.
     */
    static double[] solveSpin(double mmX, double mmX2, double mmY, double thetaRad) {
        double yX = -mmX / thetaRad;   // X pod lateral position about the pivot, +left
        double yX2 = -mmX2 / thetaRad; // X2 pod lateral position, +left
        double xY = mmY / thetaRad;    // Y pod fore/aft position, +front
        return new double[] {-xY, -yX, yX2 - yX, (yX + yX2) / 2};
    }

    private double trueTheta() { return Math.signum(unwrappedRad) * TURNS * 2 * Math.PI; }

    private double[] solveNow() {
        return solveSpin(rawX() / OctoConfig.COUNTS_PER_MM_X, rawX2() / OctoConfig.COUNTS_PER_MM_X2,
                rawY() / OctoConfig.COUNTS_PER_MM_Y, trueTheta());
    }

    private String blockReason() {
        double deg = Math.toDegrees(Math.abs(unwrappedRad));
        double target = TURNS * 360.0;
        if (deg < 1) return "no rotation yet: B zero against the wall, then spin";
        if (!lastReadValid) return "last OctoQuad read failed CRC, values are stale";
        if (jumped) return "heading jumped > 90 deg between reads: B zero and spin slower";
        if (Math.abs(deg - target) / target * 100 > MAX_TURN_ERROR_PCT) {
            return String.format(Locale.US, "%.0f deg of %.0f: a miscounted turn. Finish or B to redo", deg, target);
        }
        double track = solveNow()[2];
        if (track < MIN_TRACK_MM || track > MAX_TRACK_MM) {
            return String.format(Locale.US,
                    "track %.1f mm is impossible: pod signs disagree with the IMU, run OctoStartup", track);
        }
        return null;
    }

    private void record() {
        double scalar = headingScalar(TURNS, unwrappedRad);
        double sign = Math.signum(unwrappedRad);
        double[] g = solveNow();
        trials.add(new double[] {scalar, sign, g[0], g[1], g[2], g[3]});
        String dir = sign > 0 ? "CCW" : "CW";
        csv.writeLine(String.format(Locale.US, "%s,%.2f,%d,%d,%d,%.5f,%.2f,%.2f,%.2f,%.2f",
                dir, Math.toDegrees(unwrappedRad), rawX(), rawX2(), rawY(), scalar, g[0], g[1], g[2], g[3]));
        String line = String.format(Locale.US,
                "%s scalar %.5f  tcpX %.1f  tcpY(spin) %.1f  track %.2f  pivotOff %.1f",
                dir, scalar, g[0], g[1], g[2], g[3]);
        results.add(line);
        KLog.d("OctoGroundTruthSpin", () -> "trial " + line);
        autosave();
        zero();
    }

    private void undo() {
        if (trials.isEmpty()) return;
        trials.remove(trials.size() - 1);
        results.remove(results.size() - 1);
        csv.writeLine("# UNDO last trial");
        autosave();
    }

    /** {scalar averaged per direction then across, tcpX mean, track mean, has CW, has CCW}. */
    private double[] summary() {
        double cw = 0, ccw = 0, tcpX = 0, track = 0;
        int nCw = 0, nCcw = 0;
        for (double[] t : trials) {
            if (t[1] > 0) { ccw += t[0]; nCcw++; } else { cw += t[0]; nCw++; }
            tcpX += t[2];
            track += t[4];
        }
        int n = trials.size();
        double scalar = nCw > 0 && nCcw > 0 ? (cw / nCw + ccw / nCcw) / 2 : (cw + ccw) / n;
        return new double[] {scalar, tcpX / n, track / n, nCw, nCcw};
    }

    private String[] pasteBlock() {
        if (trials.isEmpty()) return new String[] {"// no trials yet"};
        double[] s = summary();
        String today = new java.text.SimpleDateFormat("yyyy-MM-dd", Locale.US).format(new java.util.Date());
        return new String[] {
                String.format(Locale.US, "// measured %s via OctoGroundTruthSpin, %d CW + %d CCW spins of %d turns",
                        today, (int) s[3], (int) s[4], TURNS),
                String.format(Locale.US, "IMU_HEADING_SCALAR = %.4ff;", s[0]),
                String.format(Locale.US, "TCP_OFFSET_MM_X    = %.1ff;", s[1]),
                String.format(Locale.US, "TCP_OFFSET_MM_Y    = %.1ff;  // track/2", s[2] / 2),
                String.format(Locale.US, "TRACK_WIDTH_MM     = %.2ff;", s[2]),
        };
    }

    private void autosave() {
        try { csv.flush(); } catch (java.io.IOException e) { telemetry.addLine("CSV flush failed: " + e.getMessage()); }
        OctoConfig.writeLatestSnapshot(csv.getPath(), "OctoGroundTruthSpin_LATEST.txt", telemetry,
                results, pasteBlock());
    }

    private void render(String block) {
        telemetry.addLine("SPIN " + TURNS + " turns against the wall | A record | B zero | Y undo");
        telemetry.addData("turned", "%8.1f deg  (target %d x 360)", Math.toDegrees(unwrappedRad), TURNS);
        telemetry.addData("raw X / X2 / Y", "%d / %d / %d", rawX(), rawX2(), rawY());
        if (Math.abs(unwrappedRad) > 1e-3) {
            double[] g = solveNow();
            telemetry.addData("scalar", "%.5f", headingScalar(TURNS, unwrappedRad));
            telemetry.addData("TCP_X | TCP_Y spin", "%.1f | %.1f mm", g[0], g[1]);
            telemetry.addData("track | pivot off", "%.2f | %.1f mm", g[2], g[3]);
        }
        if (block != null) telemetry.addLine("NOT READY: " + block);
        telemetry.addLine();
        cpmCheck("X ", OctoConfig.COUNTS_PER_MM_X);
        cpmCheck("X2", OctoConfig.COUNTS_PER_MM_X2);
        cpmCheck("Y ", OctoConfig.COUNTS_PER_MM_Y);
        telemetry.addLine();
        for (String r : results) telemetry.addLine(r);
        if (!trials.isEmpty() && (summary()[3] == 0 || summary()[4] == 0)) {
            telemetry.addLine("Do a spin the OTHER direction too, then paste.");
        }
        for (String s : pasteBlock()) telemetry.addLine(s);
        if (badReads > 0) telemetry.addData("bad reads", badReads);
        telemetry.addLine("Autosaved: OctoGroundTruthSpin_LATEST.txt next to " + csv.getPath());
        telemetry.update();
    }

    private void cpmCheck(String name, double cpm) {
        double off = OctoGroundTruthCpm.pctOff(cpm, OctoGroundTruthCpm.SPEC_CPM);
        telemetry.addData("cpm " + name, "%.5f  %.2f %% off spec%s", cpm, off,
                off > WARN_SPEC_PCT ? "  <- paste OctoGroundTruthCpm first" : "");
    }
}
