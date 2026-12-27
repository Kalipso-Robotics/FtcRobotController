package org.firstinspires.ftc.teamcode.kalipsorobotics.test.turret;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;

/**
 * FTC Dashboard: moves both turret servos, or just one. It moves at full speed, so keep hands clear.
 *   enableServo1 / enableServo2   which servos have power. Tick one or both. Unticked = signal off, it goes loose.
 *   servo1Pos / servo2Pos         where each one goes, 0 to 1. Starts at the zeros in TurretConfig (straight ahead).
 *   useTurretDeg + turretDeg      to test angles: the ticked servos follow this angle instead of the two positions.
 *                                 0 = straight ahead (odometry side), 90 = right, 180 = back, 270 (or -90) = left.
 *                                 It never goes past TUNER_MIN / TUNER_MAX, like auto-align.
 *
 * This OpMode never changes these boxes: they stay as you left them between runs (a deploy or restart resets them).
 * So the ticked servos move as soon as you press START.
 * Nothing is blocked: each servo goes exactly where you type. With both on the gear, positions that do not match fight.
 * Logs: KLog_Test_ServoPosTuner (see TurretServoLog).
 */
@Config
@TeleOp(name = "ServoPositionTuner", group = "Check")
public class ServoPosTuner extends OpMode {
    public static final String TAG = "Test_ServoPosTuner";
    public static boolean enableServo1 = false;
    public static boolean enableServo2 = false;
    public static double servo1Pos = TurretConfig.SERVO_1_ZERO;
    public static double servo2Pos = TurretConfig.SERVO_2_ZERO;
    public static boolean useTurretDeg = false;
    public static double turretDeg = 0;

    private Servo servo1, servo2;
    private TurretServoLog log;
    private double aimDeg = 0; // turretDeg as the angle the turret can reach, e.g. -90 as 270
    private String lastSent = "";

    @Override
    public void init() {
        servo1 = hardwareMap.get(Servo.class, "turret1");
        servo2 = hardwareMap.get(Servo.class, "turret2");
        servo1.setDirection(TurretConfig.SERVO_1_TUNER_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        servo2.setDirection(TurretConfig.SERVO_2_TUNER_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        Turret.setPwmRange(servo1);
        Turret.setPwmRange(servo2);
        log = new TurretServoLog(TAG, hardwareMap, servo1, servo2);
    }

    @Override
    public void loop() {
        // Read each box once: Dashboard writes them from its own thread.
        boolean on1 = enableServo1, on2 = enableServo2, followDeg = useTurretDeg;
        double wantedDeg = Turret.unclampedDegFor(aimDeg, turretDeg);
        aimDeg = Turret.clampTurretDeg(wantedDeg);
        double pos1 = MathFunctions.clamp(followDeg ? TurretConfig.servo1TunerPos(aimDeg) : servo1Pos, 0, 1);
        double pos2 = MathFunctions.clamp(followDeg ? TurretConfig.servo2TunerPos(aimDeg) : servo2Pos, 0, 1);

        String toSend = String.format("on1=%b typed1=%.4f on2=%b typed2=%.4f", on1, pos1, on2, pos2);
        if (!toSend.equals(lastSent)) {
            // Off first, so an unticked servo never holds against the other.
            if (!on1) turnOff(servo1);
            if (!on2) turnOff(servo2);
            if (on1) send(servo1, pos1);
            if (on2) send(servo2, pos2);
            lastSent = toSend;
            log.event("move", String.format("useTurretDeg=%b turretDeg=%.2f aimDeg=%.2f %s", followDeg, turretDeg, aimDeg, toSend));
        }

        telemetry.addLine(!on1 && !on2 ? "NOTHING HAS POWER: tick enableServo1 and / or enableServo2" : followDeg ? "Following turretDeg" : "Following servo1Pos / servo2Pos");
        telemetry.addData("turret1", "%s  %.4f = %.1f deg", on1 ? "ON " : "off", pos1, TurretConfig.servo1Deg(pos1));
        telemetry.addData("turret2", "%s  %.4f = %.1f deg", on2 ? "ON " : "off", pos2, TurretConfig.servo2Deg(pos2));
        if (followDeg) {
            telemetry.addData("turretDeg", "%.2f (reached as %.2f)%s", turretDeg, aimDeg,
                    Math.abs(wantedDeg - aimDeg) > 0.01 ? "  OUT OF RANGE: stopped at the end" : "");
        }
        if ((on1 && isPastEnd(TurretConfig.servo1Deg(pos1)))
                || (on2 && isPastEnd(TurretConfig.servo2Deg(pos2)))) {
            telemetry.addLine("Past TUNER_MIN / TUNER_MAX: watch the cable");
        }
        telemetry.addLine("Straight ahead now? Copy each ON servo's number into TurretConfig: SERVO_1_ZERO, SERVO_2_ZERO");
        log.update(telemetry);
        telemetry.update();
    }

    private static boolean isPastEnd(double deg) {
        return Math.abs(deg - Turret.clampTurretDeg(deg)) > 0.01;
    }

    private static void send(Servo servo, double pos) {
        servo.setPosition(pos);
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmEnable();
        }
    }

    /** No signal: the servo stops holding and goes loose. */
    private static void turnOff(Servo servo) {
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmDisable();
        }
    }
}
