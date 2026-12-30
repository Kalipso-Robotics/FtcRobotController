package org.firstinspires.ftc.teamcode.kalipsorobotics.test.turret;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.ksuite.dash.Config;
import org.ksuite.dash.KDash;

/**
 * KDash (settings under TurretZeroTest): find the turret's zero, then test angles from it. Both servos always get the same position.
 * It moves at full speed, so keep hands clear.
 *   1. Tick enableTurret and change zeroPos (0 to 1) until the turret points straight ahead.
 *   2. Tick useTurretDeg and change turretDeg. 0 = zeroPos, 90 = right, 180 = back, -90 (or 270) = left.
 *      It never goes past TUNER_MIN / TUNER_MAX. If the short way is blocked, it swings the long way round.
 *   3. Copy zeroPos into TurretConfig: SERVO_1_ZERO and SERVO_2_ZERO. Nothing is saved by itself.
 *
 * This OpMode never changes these boxes: they stay as you left them between runs (a deploy or restart resets them).
 * So if enableTurret is ticked, the turret moves as soon as you press START.
 * Logs: KLog_Test_TurretZeroTest (see TurretServoLog).
 */
@Config
@TeleOp(name = "TurretZeroTest", group = "Check")
public class TurretZeroTest extends OpMode {
    public static final String TAG = "Test_TurretZeroTest";
    public static boolean enableTurret = false;
    public static double zeroPos = TurretConfig.SERVO_ZERO_POS;
    public static boolean useTurretDeg = false;
    public static double turretDeg = 0;

    private Servo servo1, servo2;
    private TurretServoLog log;
    private double aimDeg = 0; // where the turret was last aimed, in TurretConfig's degrees (from its zero, not zeroPos)
    private String lastSent = "";

    @Override
    public void init() {
        servo1 = findServo("turret1");
        servo2 = findServo("turret2");
        log = new TurretServoLog(TAG, hardwareMap, servo1, servo2);
    }

    private Servo findServo(String name) {
        Servo servo = hardwareMap.get(Servo.class, name);
        servo.setDirection(Servo.Direction.FORWARD);
        Turret.setPwmRange(servo);
        return servo;
    }

    @Override
    public void init_loop() {
        KDash.update(); // so settings changed before START are in place at START
    }

    @Override
    public void loop() {
        KDash.update(); // sends last loop's numbers and puts in the settings you changed
        // Read each box once, so one loop never mixes old and new settings.
        boolean on = enableTurret, followDeg = useTurretDeg;
        double zero = MathFunctions.clamp(zeroPos, 0, 1), typedDeg = turretDeg;

        double wantedDeg = wantedDeg(aimDeg, zero, followDeg ? typedDeg : 0);
        aimDeg = Turret.clampTurretDeg(wantedDeg);
        double pos = followDeg ? Turret.servoPosFromTurretDeg(aimDeg) : zero;

        String toSend = String.format("on=%b pos=%.4f", on, pos);
        if (!toSend.equals(lastSent)) {
            move(servo1, on, pos);
            move(servo2, on, pos);
            lastSent = toSend;
            log.event("move", String.format("zeroPos=%.4f useTurretDeg=%b turretDeg=%.2f %s", zero, followDeg, typedDeg, toSend));
        }

        telemetry.addLine(!on ? "NO POWER: tick enableTurret" : followDeg ? "Step 2: following turretDeg" : "Step 1: following zeroPos");
        telemetry.addData("position of both servos", "%.4f", pos);
        if (followDeg) {
            telemetry.addData("turretDeg", "%.2f%s", typedDeg,
                    Math.abs(wantedDeg - aimDeg) > 0.01 ? "  OUT OF RANGE: stopped at the end" : "");
        } else if (zero < TurretConfig.TUNER_MIN || zero > TurretConfig.TUNER_MAX) {
            telemetry.addLine("Past TUNER_MIN / TUNER_MAX: watch the cable");
        }
        telemetry.addData("Copy into TurretConfig", "SERVO_1_ZERO = %.4f, SERVO_2_ZERO = %.4f", zero, zero);
        KDash.put("turretZero/enabled", on);
        KDash.put("turretZero/zeroPos", zero);
        KDash.put("turretZero/pos", pos);
        KDash.put("turretZero/turretDeg", followDeg ? typedDeg : 0);
        log.update(telemetry);
        telemetry.update();
    }

    /** turretDeg measured from zeroPos, as TurretConfig's degrees: the way round that fits between the two ends. */
    static double wantedDeg(double aimDeg, double zeroPos, double turretDeg) {
        return Turret.unclampedDegFor(aimDeg, Turret.turretDegFromServoPos(zeroPos) + turretDeg);
    }

    private static void move(Servo servo, boolean on, double pos) {
        if (on) servo.setPosition(pos);
        if (servo instanceof PwmControl) {
            if (on) ((PwmControl) servo).setPwmEnable();
            else ((PwmControl) servo).setPwmDisable(); // no signal: the servo goes loose
        }
    }
}
