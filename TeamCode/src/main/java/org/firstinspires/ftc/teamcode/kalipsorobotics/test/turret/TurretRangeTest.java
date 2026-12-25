package org.firstinspires.ftc.teamcode.kalipsorobotics.test.turret;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;

/**
 * Measures the turret servo's real range (is SERVO_RANGE_DEG 255, 355 or something else?).
 * Both servos move together (turret2 follows turret1 between their measured ends). It drives them with RAW positions (0..1), with none of Turret's angle/gear/zero conversions in between, so
 * what you measure is only the servo range and the gearing.
 *
 * HOW TO USE (zero and range in one go):
 *  1. INIT, START. Dpad L/R moves the servo -/+0.02 (bumper held: -/+0.002), up/down -/+0.1.
 *  2. Turn the turret until it points EXACTLY straight ahead (0 deg), and press A. That position is the true
 *     zero.
 *  3. Turn the turret CLOCKWISE (to the robot's right, the positive direction) until it points EXACTLY straight
 *     back (180 deg from A), and press B.
 *  4. The RESULT block gives the two ZEROs, SERVO_RANGE_DEG (turret degrees converted with the gear ratio in TurretConfig), and
 *     SERVO_DIRECTION. Also logged to logcat (Test_TurretRange).
 *     X / Y jump back to mark A / B to re-check.
 *  Math: turret deg per 1.0 of position = 180 / |posB - posA|; RANGE = that / gear ratio; gear ratio = TURRET_DEG_PER_SERVO_DEG.
 *
 * Gear conversions (same as TurretConfig / Turret): turretDeg = (pos - SERVO_ZERO_POS) * RANGE / SERVO_DIRECTION * ratio,
 * ratio = TURRET_DEG_PER_SERVO_DEG (60/24 * 50/84). The telemetry shows the turret angle this gives for the current
 * position and for each candidate range, measured from the zero position (positive = right, as in the real turret).
 * Back toggles ANGLE MODE: dpad then commands turret degrees through Turret.servoPosFromTurretDeg, the same code path the
 * real turret uses (dpad L/R -/+5 deg, bumper -/+0.5, up/down -/+15), so you can compare the commanded turret angle
 * with what a protractor says.
 *
 * Stay inside the turret's travel: do not wind the cables past +-180 deg of turret. Positions are limited to
 * [MIN_POS, MAX_POS] below. GP2 only.
 */
@Disabled
@TeleOp(name = "TurretRangeTest", group = "Test")
public class TurretRangeTest extends KOpMode {
    public static final String TAG = "Test_TurretRange";

    /** How far the turret turns from mark A to mark B. */
    private static final double B_MARK_DEG = 180;
    // turret1 at the turret's two limits (the wiring).
    private static final double MIN_POS = Math.min(Turret.servoPosFromTurretDeg(TurretConfig.MIN_TURRET_DEG), Turret.servoPosFromTurretDeg(TurretConfig.MAX_TURRET_DEG));
    private static final double MAX_POS = Math.max(Turret.servoPosFromTurretDeg(TurretConfig.MIN_TURRET_DEG), Turret.servoPosFromTurretDeg(TurretConfig.MAX_TURRET_DEG));
    private static final double COARSE = 0.1;
    private static final double STEP = 0.02;
    private static final double FINE = 0.002;
    private static final double[] CANDIDATE_RANGES = {255, 270, 300, 355, 360};

    /** Same conversion as Turret.turretDegFromServoPos, with a candidate range instead of SERVO_RANGE_DEG. */
    private static double turretDegAt(double servoPos, double rangeDeg) {
        double servoDeg = (servoPos - TurretConfig.SERVO_ZERO_POS) * rangeDeg / TurretConfig.SERVO_DIRECTION;
        return servoDeg * TurretConfig.TURRET_DEG_PER_SERVO_DEG;
    }

    private Servo servo;
    private TurretServoLog log;
    private Servo servo2; // null = turret2 is off in TurretConfig

    // Same as Turret: REV hubs default to 600-2400 us, which would only reach 90% of the Axon's range.
    private Servo findServo(String name) {
        Servo found = opModeUtilities.getHardwareMap().servo.get(name);
        if (found instanceof PwmControl) {
            ((PwmControl) found).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        return found;
    }

    /** Both servos turn the same gear, so turret2 goes the same part of the way between its own ends. */
    private void moveTo(double pos) {
        servo.setPosition(pos);
        if (servo2 != null) {
            servo2.setPosition(Turret.servo2PosFromTurretDeg(Turret.turretDegFromServoPos(pos)));
        }
        log.event("move", String.format("turretDeg=%.2f", Turret.turretDegFromServoPos(pos)));
    }

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        servo = findServo("turret1");
        servo2 = TurretConfig.USE_SERVO_2 ? findServo("turret2") : null;
        log = new TurretServoLog(TAG, hardwareMap, servo, servo2);

        double pos = TurretConfig.SERVO_ZERO_POS;
        Double markA = null;
        Double markB = null;
        moveTo(pos);
        boolean angleMode = false;
        boolean bAtServoLimit = false; // B was pressed with the servo stopped at its end: the turret did not make the full turn
        double turretDeg = 0;
        waitForStart();

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            double step = (gamepad2.left_bumper || gamepad2.right_bumper) ? FINE : STEP;
            boolean moved = true;
            if (kGamePad2.isBackButtonFirstPressed()) {
                angleMode = !angleMode;
                turretDeg = Turret.turretDegFromServoPos(pos);
                moved = false;
            } else if (angleMode && kGamePad2.isDpadRightFirstPressed()) {
                turretDeg += (step == FINE) ? 0.5 : 5;
                pos = Turret.servoPosFromTurretDeg(turretDeg);
            } else if (angleMode && kGamePad2.isDpadLeftFirstPressed()) {
                turretDeg -= (step == FINE) ? 0.5 : 5;
                pos = Turret.servoPosFromTurretDeg(turretDeg);
            } else if (angleMode && kGamePad2.isDpadUpFirstPressed()) {
                turretDeg += 15;
                pos = Turret.servoPosFromTurretDeg(turretDeg);
            } else if (angleMode && kGamePad2.isDpadDownFirstPressed()) {
                turretDeg -= 15;
                pos = Turret.servoPosFromTurretDeg(turretDeg);
            } else if (!angleMode && kGamePad2.isDpadRightFirstPressed()) {
                pos += step;
            } else if (!angleMode && kGamePad2.isDpadLeftFirstPressed()) {
                pos -= step;
            } else if (!angleMode && kGamePad2.isDpadUpFirstPressed()) {
                pos += COARSE;
            } else if (!angleMode && kGamePad2.isDpadDownFirstPressed()) {
                pos -= COARSE;
            } else if (kGamePad2.isButtonXFirstPressed() && markA != null) {
                pos = markA;
            } else if (kGamePad2.isButtonYFirstPressed() && markB != null) {
                pos = markB;
            } else {
                moved = false;
            }
            pos = MathFunctions.clamp(pos, MIN_POS, MAX_POS);
            if (angleMode && moved) {
                turretDeg = Turret.turretDegFromServoPos(pos); // show where the clamp actually put it
            }
            if (moved) {
                moveTo(pos);
            }
            if (kGamePad2.isButtonAFirstPressed()) {
                markA = pos;
                double a = markA;
                KLog.d(TAG, () -> String.format("event=markA pos=%.4f", a));
            }
            if (kGamePad2.isButtonBFirstPressed() && !kGamePad2.isStartButtonPressed()) { // Start+B pairs a controller
                markB = pos;
                bAtServoLimit = pos <= MIN_POS || pos >= MAX_POS;
                double b = markB;
                KLog.d(TAG, () -> String.format("event=markB pos=%.4f", b));
            }

            telemetry.addLine("GP2 dpad L/R: -/+0.02 (bumper 0.002)  up/down: -/+0.1  A: mark A  B: mark B  X/Y: go to A/B");
            telemetry.addLine("Back: toggle ANGLE MODE (dpad = turret deg via the config conversions)");
            telemetry.addData("mode", angleMode ? "ANGLE (turret deg, config conversions)" : "RAW (servo position)");
            telemetry.addLine("A = turret straight ahead (0 deg). B = turret straight back (180 deg clockwise from A).");
            telemetry.addData("room needed for 180 deg", "%.2f of position (at config range %.0f); A must be that far from an end",
                    B_MARK_DEG / TurretConfig.TURRET_DEG_PER_SERVO_DEG / TurretConfig.SERVO_RANGE_DEG, TurretConfig.SERVO_RANGE_DEG);
            telemetry.addData("servo position", "%.4f   (allowed %.2f..%.2f)", pos, MIN_POS, MAX_POS);
            telemetry.addData("mark A", markA == null ? "not set" : String.format("%.4f", markA));
            telemetry.addData("mark B", markB == null ? "not set" : String.format("%.4f", markB));
            telemetry.addData("turret angle at this position (config)", "%.1f deg from zero (zero pos %.4f)",
                    Turret.turretDegFromServoPos(pos), TurretConfig.SERVO_ZERO_POS);
            telemetry.addData("config range / ratio", "%.0f deg / %.4f", TurretConfig.SERVO_RANGE_DEG, TurretConfig.TURRET_DEG_PER_SERVO_DEG);
            String servoRangeLine = "not measured yet: press A (turret 0 deg), then B (turret 180 deg clockwise)"; // always the LAST telemetry line
            if (markA != null && markB != null) {
                double delta = Math.abs(markB - markA);
                telemetry.addData("deltaPos A to B", "%.4f", delta);
                if (bAtServoLimit) {
                    telemetry.addLine(String.format("B is AT THE SERVO LIMIT (%.3f / %.3f)", MIN_POS, MAX_POS) + ": the servo ran out of travel before the turret"
                            + " finished the turn. Redo: set mark A closer to the opposite end of the travel, then turn again.");
                    servoRangeLine = "invalid: B hit the servo limit, redo A and B";
                } else if (delta < 0.2) {
                    telemetry.addLine("deltaPos is small: A (0 deg) and B (180 deg) should be about 0.4-0.6 apart.");
                    servoRangeLine = "invalid: A and B are too close together";
                } else {
                    double turretDegPerPos = B_MARK_DEG / delta; // turret degrees per 1.0 of servo position
                    double ratio = TurretConfig.TURRET_DEG_PER_SERVO_DEG;
                    double rangeDeg = turretDegPerPos / ratio; // assuming the gear ratio is right
                    int direction = (markB - markA) < 0 ? -1 : 1; // turned clockwise (positive): -1 means position went down
                    servoRangeLine = String.format("%.1f deg   (config now %.0f)", rangeDeg, TurretConfig.SERVO_RANGE_DEG);
                    telemetry.addLine("=== RESULT (A = turret 0 deg, B = turret 180 deg clockwise) ===");
                    telemetry.addData("zeros", "%s   (config now %.4f, %.4f)", TurretConfig.zerosAt(Turret.turretDegFromServoPos(markA)),
                            TurretConfig.SERVO_1_ZERO, TurretConfig.SERVO_2_ZERO);
                    telemetry.addData("SERVO_RANGE_DEG", "%.1f   (config now %.0f)  if the gear ratio %.4f is right", rangeDeg, TurretConfig.SERVO_RANGE_DEG, ratio);
                    telemetry.addData("SERVO_DIRECTION", "%d   (config now %d)", direction, TurretConfig.SERVO_DIRECTION);
                    telemetry.addData("range formula", "%.0f turret deg / deltaPos %.4f / gear ratio %.4f = %.1f", B_MARK_DEG, delta, ratio, rangeDeg);
                    double zero = markA;
                    KLog.d(TAG, () -> String.format("event=result zeroPos=%.4f rangeDeg=%.2f direction=%d deltaPos=%.4f turretDegPerPos=%.2f gearRatio=%.4f",
                            zero, rangeDeg, direction, delta, turretDegPerPos, ratio));
                }
                telemetry.addData("config: A to B", "A = %.1f deg, B = %.1f deg, turret turns %.1f deg",
                        Turret.turretDegFromServoPos(markA), Turret.turretDegFromServoPos(markB),
                        Math.abs(Turret.turretDegFromServoPos(markB) - Turret.turretDegFromServoPos(markA)));
                for (double range : CANDIDATE_RANGES) {
                    telemetry.addData(String.format("if range = %.0f", range), "horn turns %.1f deg, turret turns %.1f deg (A %.1f, B %.1f from zero)",
                            delta * range, delta * range * TurretConfig.TURRET_DEG_PER_SERVO_DEG,
                            turretDegAt(markA, range), turretDegAt(markB, range));
                }
                telemetry.addLine("RANGE = turret deg between A and B / deltaPos / gear ratio (TURRET_DEG_PER_SERVO_DEG)");
            }
            log.update(telemetry);
            telemetry.addData("SERVO RANGE", servoRangeLine); // last line, so it is the first thing you read at the bottom
            telemetry.update();
        }
        cleanupRobot();
    }
}
