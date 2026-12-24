package org.firstinspires.ftc.teamcode.kalipsorobotics.test.turret;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KOpMode;

/**
 * Hand-driven check of the turret servo. Pattern source: decode/calibrations/StopperCalibration (KOpMode skeleton).
 * GP2: dpad left/right = -/+5 deg, hold either bumper + dpad = -/+0.5 deg (finding true zero), A = 0, X = +170, Y = -170 (= 190).
 * GP2 left stick pushed toward a cardinal = point there: up 0, right +90, left -90, down 180 (Turret.reachableDegFor:
 * short way unless it crosses a stop, so down lands on +180 from the right side and -180 from the left).
 * Targets past the limit show up as isClamped.
 * Range check: dpad to 90 deg; if the turret doesn't turn a true 90,
 * true TurretConfig.SERVO_RANGE_DEG = current * actual turret deg / requested deg.
 * Finding true zero: INIT holds the zero from TurretConfig; nudge with bumper + dpad until the turret points straight ahead, then
 * copy the number on the screen into TurretConfig.TUNER_ZERO (it covers both servos). Positive deg = turret turns right (clockwise from above).
 */
@TeleOp(name = "TurretServoTest", group = "Check")
public class TurretServoTest extends KOpMode {
    public static final String TAG = "Test_Turret";
    private static final double STEP_DEG = 5;
    private static final double FINE_STEP_DEG = 0.5;
    private static final double EXTREME_DEG = 170;
    private static final double STICK_DEADZONE = 0.7;

    @Override
    public void runOpMode() throws InterruptedException {
        initializeRobot();
        Turret turret = Turret.getInstance(opModeUtilities);
        TurretServoLog log = new TurretServoLog(TAG, hardwareMap, hardwareMap.servo.get("turret1"),
                TurretConfig.USE_SERVO_2 ? hardwareMap.servo.get("turret2") : null);
        double targetDeg = 0;
        double lastStickDeg = Double.NaN; // fire once per push so the dpad can still nudge afterwards
        waitForStart();

        while (opModeIsActive()) {
            opModeUtilities.clearBulkCache();
            boolean changed = true;
            double stickX = gamepad2.left_stick_x;
            double stickUp = -gamepad2.left_stick_y; // gamepad y is negative when pushed up
            double stickDeg = Double.NaN;
            if (Math.hypot(stickX, stickUp) > STICK_DEADZONE) {
                // Up = 0, right = +90 (turret's positive = right), snapped to the nearest 90.
                stickDeg = Math.round(Math.toDegrees(Math.atan2(stickX, stickUp)) / 90) * 90;
            }
            boolean stickNew = !Double.isNaN(stickDeg) && stickDeg != lastStickDeg;
            lastStickDeg = stickDeg;
            double step = (gamepad2.left_bumper || gamepad2.right_bumper) ? FINE_STEP_DEG : STEP_DEG;
            if (stickNew) {
                targetDeg = Turret.reachableDegFor(targetDeg, stickDeg);
            } else if (kGamePad2.isDpadRightFirstPressed()) {
                targetDeg += step;
            } else if (kGamePad2.isDpadLeftFirstPressed()) {
                targetDeg -= step;
            } else if (kGamePad2.isButtonAFirstPressed()) {
                targetDeg = 0;
            } else if (kGamePad2.isButtonXFirstPressed()) {
                targetDeg = EXTREME_DEG;
            } else if (kGamePad2.isButtonYFirstPressed()) {
                targetDeg = Turret.reachableDegFor(targetDeg, -EXTREME_DEG);
            } else {
                changed = false;
            }
            if (changed) {
                turret.setAngleDeg(targetDeg);
                double requested = targetDeg;
                log.event("target", String.format("requestedDeg=%.1f commandedDeg=%.1f clamped=%s tunerZeroHere=%.4f", requested, turret.getAngleDeg(),
                        turret.isClamped(), TurretConfig.tunerZeroFor(Turret.servoPosFromTurretDeg(turret.getAngleDeg()))));
                targetDeg = turret.getAngleDeg(); // after the clamp, so the next step back moves right away
            }

            telemetry.addLine("GP2 dpad L/R: -/+5 deg   hold bumper + dpad: -/+0.5 deg   A: zero");
            telemetry.addLine("GP2 left stick: up 0, right +90, left -90, down 180 (stays on current side)");
            telemetry.addLine("Not a true 90? SERVO_RANGE_DEG = current * actual / requested");
            telemetry.addData("Straight ahead now? Set TurretConfig.TUNER_ZERO to", "%.4f",
                    TurretConfig.tunerZeroFor(Turret.servoPosFromTurretDeg(turret.getAngleDeg())));
            telemetry.addData("servo range", "%.0f deg", TurretConfig.SERVO_RANGE_DEG);
            telemetry.addData("requestedDeg", "%.1f", targetDeg);
            telemetry.addData("commandedDeg", "%.1f", turret.getAngleDeg());
            telemetry.addData("servoPos", "%.4f", Turret.servoPosFromTurretDeg(turret.getAngleDeg()));
            telemetry.addData("isClamped", turret.isClamped());
            telemetry.addData("isMoving", turret.isMoving());
            log.update(telemetry);
            telemetry.update();
        }
        cleanupRobot();
    }
}
