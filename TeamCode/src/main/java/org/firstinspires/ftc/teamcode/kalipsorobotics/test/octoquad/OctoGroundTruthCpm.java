package org.firstinspires.ftc.teamcode.kalipsorobotics.test.octoquad;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KFileWriter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Ground-truth counts/mm for X, X2 and Y. Raw encoder counts divided by a distance you TAPE
 * AFTER the push. Nothing else.
 *
 * Deliberately independent of the rest of the odometry stack: no localizer, no pose, no IMU, no
 * seeds, no OctoConfig floats. From OctoConfig it takes only the wiring facts (hardware name,
 * channel numbers, INVERT_* booleans), so the counts it sees are signed exactly like the board's.
 * The reference value is goBILDA's published spec, hardcoded below, not OctoConfig.POD_WHEEL_MM.
 *
 * WHY THE DISTANCE IS ENTERED, NOT A CONSTANT: OctoTune divides by a fixed PUSH_*_IN. On
 * 2026-12-10 and 2026-12-05 the stops were set so the robot really moved ~33 in, not 48. Both X
 * pods agreed with each other to 0.3% at 68% of spec, which no slipping pod does. Here the
 * distance is whatever the robot actually moved, measured off the floor.
 *
 * PROCEDURE (by hand, nothing drives a motor):
 *   1. Put a strip of tape on the floor at a robot reference point. WHERE matters if the robot
 *      twists: a mark off the pods' line picks up (lever arm x twist). X push: middle of the
 *      front or back face (the two X pods average to the centreline). Y push: on the side face,
 *      level with the Y pod fore/aft.
 *   2. B to zero.
 *   3. Push straight FORWARD (X, X2) or LEFT (Y) roughly 48 in along a wall. Any length works,
 *      longer is more accurate: 1/16 in over 48 in is 0.13%.
 *   4. Mark the same point again. Tape the floor mark to floor mark distance.
 *   5. Dial it in: dpad up/down +-1 in, right/left +-1/16 in. EVERY push needs a dpad press,
 *      even if the value already shown is right, so a previous push's distance never carries
 *      over. A to record.
 *   Do 3+ pushes per axis. The spread of the trials IS the error bar.
 *
 * BUTTONS:  A record   B zero   Y undo last trial
 */
@TeleOp(name = "Octo Ground Truth CPM", group = "Tune")
public class OctoGroundTruthCpm extends LinearOpMode {

    // goBILDA 4-Bar Odometry Pod (3110-0001-0001), from goBILDA's product page: 2000 counts per
    // revolution (quadrature, all four edges), 32 mm wheel. goBILDA lists 19.89436789 ticks/mm.
    static final double SPEC_CPR = 2000.0;
    static final double SPEC_WHEEL_MM = 32.0;
    static final double SPEC_CPM = SPEC_CPR / (Math.PI * SPEC_WHEEL_MM);

    private static final double MM_PER_IN = 25.4;
    /** Above this off spec, re-tape before believing it. Rubber compression is ~1%, not 5. */
    private static final double WARN_SPEC_PCT = 3.0;
    /** X and X2 see the same travel on a straight push; past this one of them slipped. */
    private static final double WARN_X_X2_PCT = 1.0;
    /** A push shorter than this is mostly tape-read error. */
    private static final double MIN_PUSH_IN = 24.0;

    private final OctoQuad.EncoderDataBlock enc = new OctoQuad.EncoderDataBlock();
    private final List<Double> trialsX = new ArrayList<>();
    private final List<Double> trialsX2 = new ArrayList<>();
    private final List<Double> trialsY = new ArrayList<>();
    /** Which list each trial went into, for undo. 'X' means X and X2 together. */
    private final List<Character> history = new ArrayList<>();

    private int absX, absX2, absY;
    private int zeroX, zeroX2, zeroY;
    private int badReads;
    /** Last read passed CRC. False freezes abs* at the last good frame, so A must wait. */
    private boolean lastReadValid;
    /** Software zero only lands on a real frame; a bad first read would zero at 0. */
    private boolean haveData;
    /** Cleared by record(); any dpad press sets it. The distance is per push, never a carry-over. */
    private boolean distanceDialed;
    private final ElapsedTime clock = new ElapsedTime();
    private double distanceIn = 48.0;
    private KFileWriter csv;

    @Override
    public void runOpMode() {
        OctoQuad q = hardwareMap.get(OctoQuad.class, OctoConfig.HARDWARE_NAME);
        q.setChannelBankConfig(OctoQuad.ChannelBankConfig.ALL_QUADRATURE);
        q.setI2cRecoveryMode(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);
        OctoConfig.setEncoderDirection(q, OctoConfig.CH_X, OctoConfig.INVERT_X);
        OctoConfig.setEncoderDirection(q, OctoConfig.CH_Y, OctoConfig.INVERT_Y);
        OctoConfig.setEncoderDirection(q, OctoConfig.CH_X2, OctoConfig.INVERT_X2);

        csv = new KFileWriter("OctoGroundTruthCpm", new OpModeUtilities(hardwareMap, this, telemetry));
        csv.writeLine(String.format(Locale.US,
                "# spec cpr=%.0f wheelMm=%.1f cpm=%.5f invX=%b invY=%b invX2=%b",
                SPEC_CPR, SPEC_WHEEL_MM, SPEC_CPM,
                OctoConfig.INVERT_X, OctoConfig.INVERT_Y, OctoConfig.INVERT_X2));
        csv.writeLine("axis,distance_in,distance_mm,rawX,rawX2,rawY,cpmX,cpmX2,cpmY");
        csv.writeLine("# per-loop samples: S,t_s,rawX,rawX2,rawY,valid  (raw = since last zero)");

        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
        telemetry.addLine("OCTO GROUND TRUTH CPM: raw counts / taped floor distance.");
        telemetry.addLine("Tape a floor mark at a robot edge, B zero, push, mark again, tape it.");
        telemetry.addLine("Press START.");
        telemetry.update();
        waitForStart();

        try {
            while (opModeIsActive()) {
                read(q);
                csv.writeLine(String.format(Locale.US, "S,%.3f,%d,%d,%d,%b",
                        clock.seconds(), rawX(), rawX2(), rawY(), lastReadValid));
                if (gamepad1.bWasPressed()) { zero(); csv.writeLine("# ZERO"); }
                if (gamepad1.dpadUpWasPressed()) { distanceIn += 1.0; distanceDialed = true; }
                if (gamepad1.dpadDownWasPressed()) { distanceIn = Math.max(0, distanceIn - 1.0); distanceDialed = true; }
                if (gamepad1.dpadRightWasPressed()) { distanceIn += 1.0 / 16; distanceDialed = true; }
                if (gamepad1.dpadLeftWasPressed()) { distanceIn = Math.max(0, distanceIn - 1.0 / 16); distanceDialed = true; }
                if (gamepad1.yWasPressed()) undo();
                String block = blockReason();
                if (gamepad1.aWasPressed() && block == null) record();
                render(block);
            }
        } finally {
            csv.close();
        }
    }

    private void read(OctoQuad q) {
        q.readAllEncoderData(enc);
        lastReadValid = enc.isDataValid();
        if (!lastReadValid) { badReads++; return; }
        absX = enc.positions[OctoConfig.CH_X];
        absX2 = enc.positions[OctoConfig.CH_X2];
        absY = enc.positions[OctoConfig.CH_Y];
        if (!haveData) { haveData = true; zero(); }
    }

    private int rawX()  { return absX - zeroX; }
    private int rawX2() { return absX2 - zeroX2; }
    private int rawY()  { return absY - zeroY; }

    private void zero() { zeroX = absX; zeroX2 = absX2; zeroY = absY; }

    /** A push along X moves both parallel pods; a push along Y moves the perpendicular one. */
    static boolean isXPush(int rawX, int rawX2, int rawY) {
        return Math.abs(rawX) + Math.abs(rawX2) > 2 * Math.abs(rawY);
    }

    static double cpm(int counts, double distanceMm) { return counts / distanceMm; }

    static double pctOff(double value, double reference) {
        return Math.abs(value - reference) / reference * 100.0;
    }

    private String blockReason() {
        if (distanceIn < MIN_PUSH_IN) {
            return String.format(Locale.US, "distance %.2f in < %.0f in minimum", distanceIn, MIN_PUSH_IN);
        }
        boolean x = isXPush(rawX(), rawX2(), rawY());
        int[] inAxis = x ? new int[] {rawX(), rawX2()} : new int[] {rawY()};
        String pods = x ? "X or X2" : "Y";
        for (int c : inAxis) {
            if (c == 0) return pods + " reads 0: B zero then push, or the pod is not reaching the board";
            if (c < 0) {
                return pods + " counted NEGATIVE. Wrong direction pushed, or "
                        + "INVERT_* is wrong: run OctoStartup.";
            }
        }
        if (!lastReadValid) return "last OctoQuad read failed CRC, counts are stale";
        if (!distanceDialed) return "dial the taped distance for THIS push (dpad, any press)";
        for (int c : inAxis) {
            // Loose on purpose: admits a 48 mm Swingarm pod (0.67x) so a wrong pod still shows up,
            // rejects a dead pod, a misdetected axis and one-count jitter after record().
            double ratio = cpm(c, distanceIn * MM_PER_IN) / SPEC_CPM;
            if (ratio < 0.5 || ratio > 1.5) {
                return String.format(Locale.US, "counts are %.0f%% of spec for the dialed distance: "
                        + "dead pod, wrong axis, or distance mis-dialed", ratio * 100);
            }
        }
        if (x && pctOff(rawX(), rawX2()) > WARN_X_X2_PCT) {
            return "X and X2 disagree: a pod slipped or the push twisted, B and redo";
        }
        return null;
    }

    private void record() {
        double mm = distanceIn * MM_PER_IN;
        boolean x = isXPush(rawX(), rawX2(), rawY());
        double cx = cpm(rawX(), mm), cx2 = cpm(rawX2(), mm), cy = cpm(rawY(), mm);
        if (x) { trialsX.add(cx); trialsX2.add(cx2); history.add('X'); }
        else   { trialsY.add(cy); history.add('Y'); }
        csv.writeLine(String.format(Locale.US, "%s,%.4f,%.2f,%d,%d,%d,%.5f,%.5f,%.5f",
                x ? "X" : "Y", distanceIn, mm, rawX(), rawX2(), rawY(), cx, cx2, cy));
        flush();
        KLog.d("OctoGroundTruthCpm", () -> String.format(Locale.US,
                "trial axis=%s distMm=%.1f rawX=%d rawX2=%d rawY=%d cpmX=%.5f cpmX2=%.5f cpmY=%.5f",
                x ? "X" : "Y", mm, rawX(), rawX2(), rawY(), cx, cx2, cy));
        zero();
        distanceDialed = false;
    }

    private void undo() {
        if (history.isEmpty()) return;
        char last = history.remove(history.size() - 1);
        if (last == 'X') { trialsX.remove(trialsX.size() - 1); trialsX2.remove(trialsX2.size() - 1); }
        else trialsY.remove(trialsY.size() - 1);
        csv.writeLine("# UNDO last " + last + " trial");
        flush();
    }

    private void render(String block) {
        double mm = distanceIn * MM_PER_IN;
        boolean x = isXPush(rawX(), rawX2(), rawY());
        telemetry.addLine("A record | B zero | Y undo | dpad distance");
        telemetry.addData("distance", "%7.4f in = %.1f mm  (taped, floor mark to mark)", distanceIn, mm);
        telemetry.addData("detected", x ? "X push (forward)" : "Y push (left)");
        telemetry.addData("raw X / X2 / Y", "%d / %d / %d", rawX(), rawX2(), rawY());
        // No live counts/mm here on purpose: seeing it while dialing invites nudging the distance
        // until it reads spec. The answer appears in the trial summary after A.
        if (x) {
            double agree = pctOff(rawX(), rawX2());
            telemetry.addData("X vs X2", "%.2f %%%s", agree,
                    agree > WARN_X_X2_PCT ? "  <- a pod slipped or the push twisted, redo" : "");
        }
        if (block != null) telemetry.addLine("NOT READY: " + block);
        telemetry.addLine();
        telemetry.addData("spec", "%.5f counts/mm (goBILDA 4-Bar, %.0f CPR, %.0f mm)",
                SPEC_CPM, SPEC_CPR, SPEC_WHEEL_MM);
        summary("X ", trialsX);
        summary("X2", trialsX2);
        summary("Y ", trialsY);
        if (badReads > 0) telemetry.addData("bad reads", badReads);
        telemetry.addLine("CSV: " + csv.getPath());
        telemetry.update();
    }

    private void summary(String name, List<Double> t) {
        if (t.isEmpty()) { telemetry.addData(name, "no trials"); return; }
        double sum = 0, min = Double.MAX_VALUE, max = -Double.MAX_VALUE;
        for (double v : t) { sum += v; min = Math.min(min, v); max = Math.max(max, v); }
        double mean = sum / t.size();
        double off = pctOff(mean, SPEC_CPM);
        telemetry.addData(name, "n=%d mean %.5f  spread %.2f %%  off spec %.2f %%%s",
                t.size(), mean, pctOff(max, min), off,
                off > WARN_SPEC_PCT ? " <- RE-TAPE" : "");
    }

    private void flush() {
        try { csv.flush(); } catch (java.io.IOException e) { telemetry.addLine("CSV flush failed: " + e.getMessage()); }
    }
}
