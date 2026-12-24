package org.firstinspires.ftc.teamcode.kalipsorobotics.test.turret;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;

/**
 * FTC Dashboard: type turretDeg, set enableTurret to true, and both servos turn the turret there together.
 * 0 = straight ahead (TurretConfig.TUNER_ZERO), + = right, - = left. It moves at full speed, so keep hands clear.
 *
 * To set each servo by itself: set directMode to true, then change servo1Pos OR servo2Pos (0 to 1, -1 = off). Only the
 * servo you changed gets power; the other's signal is turned off first, so they cannot fight through the gear.
 * directBoth = true powers both, once their positions are close to lined up.
 * Positions past the measured ends can hit the hard stop.
 * Logs: KLog_Test_ServoPosTuner (see TurretServoLog).
 */

// 1 0.82 min 0.07 max
// 2 0.77 min 0.03 max
@Config
@TeleOp(name = "ServoPositionTuner", group = "Check")
public class ServoPosTuner extends OpMode {
    public static final String TAG = "Test_ServoPosTuner";
    public static boolean enableTurret = false;
    public static double turretDeg = 0;
    public static boolean directMode = false; // true = servo1Pos / servo2Pos instead of turretDeg
    public static boolean directBoth = false; // directMode: false = only the servo you change has power, true = both
    public static double servo1Pos = 0;
    public static double servo2Pos = 0;

    private Servo servo1, servo2;
    private TurretServoLog log;
    private boolean wasEnabled = false;
    private double lastServo1Pos = Double.NaN, lastServo2Pos = Double.NaN;
    private boolean bothSent = false; // both servos were last sent these positions, with power on
    private static final double MAX_APART_DEG = 10; // further apart than this, never power both
    static final int NONE = 0, ONLY_1 = 1, ONLY_2 = 2, BOTH = 3;

    @Override
    public void init() {
        servo1 = hardwareMap.get(Servo.class, "turret1");
        servo2 = hardwareMap.get(Servo.class, "turret2");
        servo1.setDirection(TurretConfig.SERVO_1_TUNER_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        servo2.setDirection(TurretConfig.SERVO_2_TUNER_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        enableTurret = false; // Dashboard keeps the last run's value: nothing may move until it is turned on again
        directMode = false;
        directBoth = false;
        log = new TurretServoLog(TAG, hardwareMap, servo1, servo2);
    }

    @Override
    public void loop() {
        // 0 = the MIN end, 1 = the MAX end. Both servos go the same part of the way, so they never fight.
        double wantedTravel = TurretConfig.TUNER_ZERO + turretDeg / TurretConfig.TUNER_TRAVEL_DEG;
        double travel = Range.clip(wantedTravel, 0, 1);
        if (!directMode) {
            double target1 = positionAt(travel, TurretConfig.SERVO_1_TUNER_MIN, TurretConfig.SERVO_1_TUNER_MAX);
            double target2 = positionAt(travel, TurretConfig.SERVO_2_TUNER_MIN, TurretConfig.SERVO_2_TUNER_MAX);
            if (servo1Pos != target1 || servo2Pos != target2) {
                servo1Pos = target1;
                servo2Pos = target2;
                FtcDashboard.getInstance().updateConfig(); // show them in the boxes, ready for directMode
            }
        }
        double pos1 = servo1Pos, pos2 = servo2Pos; // read once: Dashboard writes them from its own thread
        boolean powerBoth = !directMode || directBoth;
        boolean changed1 = pos1 != lastServo1Pos, changed2 = pos2 != lastServo2Pos;
        // Only matters when both would hold: one that is off (-1) cannot fight.
        double apartDeg = pos1 < 0 || pos2 < 0 ? 0 : TurretConfig.TUNER_TRAVEL_DEG
                * (travelAt(pos1, TurretConfig.SERVO_1_TUNER_MIN, TurretConfig.SERVO_1_TUNER_MAX)
                - travelAt(pos2, TurretConfig.SERVO_2_TUNER_MIN, TurretConfig.SERVO_2_TUNER_MAX));
        int power = servosToPower(powerBoth, bothSent, changed1, changed2, apartDeg);
        if (enableTurret && power != NONE) {
            // Off first, so the two never hold at the same time.
            if (power == ONLY_1) turnOff(servo2);
            if (power == ONLY_2) turnOff(servo1);
            if (power != ONLY_2) send(servo1, pos1);
            if (power != ONLY_1) send(servo2, pos2);
            bothSent = power == BOTH;
            lastServo1Pos = pos1;
            lastServo2Pos = pos2;
            log.event("move", String.format("direct=%b power=%s typed1=%.4f typed2=%.4f turretDeg=%.2f clipped=%b tunerZero=%.4f ends1=%.4f..%.4f ends2=%.4f..%.4f",
                    directMode, power == BOTH ? "both" : power == ONLY_1 ? "only1" : "only2", pos1, pos2, turretDeg,
                    !directMode && travel != wantedTravel, TurretConfig.TUNER_ZERO, TurretConfig.SERVO_1_TUNER_MIN,
                    TurretConfig.SERVO_1_TUNER_MAX, TurretConfig.SERVO_2_TUNER_MIN, TurretConfig.SERVO_2_TUNER_MAX));
        } else if (!directMode && (changed1 || changed2)) { // not enabled: directMode starts from these, so only an edit after that counts
            lastServo1Pos = pos1;
            lastServo2Pos = pos2;
            bothSent = false;
        }
        if (enableTurret != wasEnabled) {
            wasEnabled = enableTurret;
            log.event("enable", "on=" + enableTurret);
        }

        telemetry.addLine(enableTurret ? (!directMode ? "MOVING: follows turretDeg"
                : directBoth ? "MOVING: BOTH servos, servo1Pos and servo2Pos" : "MOVING: only the servo you change has power") : "NOT MOVING: set enableTurret to true on the Dashboard");
        if (directMode && directBoth && Math.abs(apartDeg) > MAX_APART_DEG) {
            telemetry.addData("NOT SENT", "the two positions are %.1f deg apart, they would fight", apartDeg);
        }
        if (directMode && !directBoth && changed1 && changed2) {
            telemetry.addLine("NOT SENT if both are changed: change one at a time, or set directBoth to true");
        }
        if (!directMode && travel != wantedTravel) {
            telemetry.addLine("turretDeg is OUT OF RANGE: stopped at the end of the travel");
        }

        if (!directMode) {
            telemetry.addData("turretDeg", turretDeg);
        }
        telemetry.addData("turret1 target", pos1 < 0 ? "OFF" : String.format("%.4f", pos1));
        telemetry.addData("turret2 target", pos2 < 0 ? "OFF" : String.format("%.4f", pos2));
        // The same number from both servos when they are lined up.
        double zero1 = travelAt(pos1, TurretConfig.SERVO_1_TUNER_MIN, TurretConfig.SERVO_1_TUNER_MAX);
        double zero2 = travelAt(pos2, TurretConfig.SERVO_2_TUNER_MIN, TurretConfig.SERVO_2_TUNER_MAX);
        telemetry.addData("Straight ahead now? Set TUNER_ZERO to", "%s (turret2 says %s). Use the servo that is ON",
                pos1 < 0 ? "-" : String.format("%.4f", zero1), pos2 < 0 ? "-" : String.format("%.4f", zero2));
        if ((pos1 >= 0 && (zero1 < -0.001 || zero1 > 1.001)) || (pos2 >= 0 && (zero2 < -0.001 || zero2 > 1.001))) {
            telemetry.addLine("PAST A MEASURED END: may be pushing on the hard stop");
        }
        log.update(telemetry);
        telemetry.update();
    }

    /** Which servos to send to now. One at a time: only the changed one, and none if both changed (which one is meant?). */
    static int servosToPower(boolean powerBoth, boolean bothSent, boolean changed1, boolean changed2, double apartDeg) {
        if (powerBoth) {
            boolean needed = changed1 || changed2 || !bothSent;
            return needed && Math.abs(apartDeg) <= MAX_APART_DEG ? BOTH : NONE;
        }
        if (changed1 == changed2) {
            return NONE;
        }
        return changed1 ? ONLY_1 : ONLY_2;
    }

    /** Below 0 turns the servo off. */
    private static void send(Servo servo, double pos) {
        if (pos < 0) {
            turnOff(servo);
            return;
        }
        servo.setPosition(Math.min(pos, 1));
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

    private static double positionAt(double travel, double min, double max) {
        return min + travel * (max - min);
    }

    private static double travelAt(double pos, double min, double max) {
        return (pos - min) / (max - min);
    }
}
