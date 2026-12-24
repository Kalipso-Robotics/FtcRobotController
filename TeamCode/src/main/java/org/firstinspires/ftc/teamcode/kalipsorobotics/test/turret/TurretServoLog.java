package org.firstinspires.ftc.teamcode.kalipsorobotics.test.turret;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.Locale;

/**
 * The same telemetry and logs for every turret servo test. Read back with: adb logcat -d | grep KLog_ + the test's TAG.
 *   event=config  once: every TurretConfig number in use
 *   event=servo   once per servo: hub port and PWM range
 *   event=...     every move or button, with both servos after it
 *   event=status  once a second
 * The servos have no encoder: positions are what was SENT, not where the turret is. gapDeg = how far apart (turret
 * degrees) the two servos are told to be. Not 0 = they fight through the gear. Volts dropping while still = stalled or fighting.
 */
public class TurretServoLog {
    private static final long STATUS_MS = 1000;
    private static final double GAP_WARNING_DEG = 1;

    private final String tag;
    private final HardwareMap hardwareMap;
    private final Servo servo1;
    private final Servo servo2; // null = not used
    private long lastStatusMs = 0;

    public TurretServoLog(String tag, HardwareMap hardwareMap, Servo servo1, Servo servo2) {
        this.tag = tag;
        this.hardwareMap = hardwareMap;
        this.servo1 = servo1;
        this.servo2 = servo2;
        KLog.setDebug(true); // these tests exist to be read back from the log
        KLog.d(tag, () -> String.format(Locale.US, "event=config tuner1=%.4f..%.4f tuner2=%.4f..%.4f tunerZero=%.4f useServo2=%b"
                        + " zeroPos1=%.4f zeroPos2=%.4f limitsDeg=%.1f..%.1f dir1=%d dir2=%d rangeDeg=%.1f ratio=%.4f",
                TurretConfig.SERVO_1_TUNER_MIN, TurretConfig.SERVO_1_TUNER_MAX, TurretConfig.SERVO_2_TUNER_MIN, TurretConfig.SERVO_2_TUNER_MAX,
                TurretConfig.TUNER_ZERO, TurretConfig.USE_SERVO_2, TurretConfig.SERVO_ZERO_POS, TurretConfig.SERVO_2_ZERO_POS,
                TurretConfig.MIN_TURRET_DEG, TurretConfig.MAX_TURRET_DEG, TurretConfig.SERVO_DIRECTION, TurretConfig.SERVO_2_DIRECTION,
                TurretConfig.SERVO_RANGE_DEG, TurretConfig.TURRET_DEG_PER_SERVO_DEG));
        logHardware("turret1", servo1);
        logHardware("turret2", servo2);
    }

    private void logHardware(String name, Servo servo) {
        KLog.d(tag, () -> servo == null ? "event=servo name=" + name + " NOT USED"
                : String.format(Locale.US, "event=servo name=%s port=%d hub=\"%s\" pwmUs=%.0f..%.0f direction=%s", name, servo.getPortNumber(),
                servo.getController().getConnectionInfo(), pwmRange(servo).usPulseLower, pwmRange(servo).usPulseUpper, servo.getDirection()));
    }

    /** Call right after a move or a button. details = extra "key=value" text. */
    public void event(String event, String details) {
        KLog.d(tag, () -> "event=" + event + " " + details + " " + servoText());
    }

    /** Call every loop, before telemetry.update(). */
    public void update(Telemetry telemetry) {
        SharedData.refreshVoltage(hardwareMap); // reads the sensor at most twice a second
        telemetry.addLine("--- SENT TO THE SERVOS (no encoder) ---");
        telemetry.addData("turret1", screenText(servo1));
        telemetry.addData("turret2", servo2 == null ? "NOT USED" : screenText(servo2));
        double gapDeg = gapDeg();
        telemetry.addData("servos apart by", "%.2f deg %s", gapDeg, isOn(servo1) && isOn(servo2) && Math.abs(gapDeg) > GAP_WARNING_DEG ? "<< FIGHTING if both are on the gear" : "");
        telemetry.addData("battery", "%.2f V", SharedData.getVoltage());
        long nowMs = System.currentTimeMillis();
        if (nowMs - lastStatusMs >= STATUS_MS) {
            lastStatusMs = nowMs;
            event("status", "");
        }
    }

    private String servoText() {
        return String.format(Locale.US, "pos1=%.4f us1=%.0f on1=%b pos2=%.4f us2=%.0f on2=%b gapDeg=%.2f volts=%.2f",
                position(servo1), pulseUs(servo1), isOn(servo1), position(servo2), pulseUs(servo2), isOn(servo2), gapDeg(), SharedData.getVoltage());
    }

    private static String screenText(Servo servo) {
        return String.format(Locale.US, "%.4f  %.0f us  signal %s", position(servo), pulseUs(servo), isOn(servo) ? "ON" : "OFF");
    }

    /** turret1 minus turret2, in turret degrees, from where each is between its own two ends. NaN with one servo. */
    private double gapDeg() {
        return gapDeg(pulseUs(servo1), pulseUs(servo2));
    }

    static double gapDeg(double us1, double us2) {
        double travel1 = ((us1 - 500) / 2000 - TurretConfig.SERVO_MIN_POS) / (TurretConfig.SERVO_MAX_POS - TurretConfig.SERVO_MIN_POS);
        double travel2 = ((us2 - 500) / 2000 - TurretConfig.SERVO_2_MIN_POS) / (TurretConfig.SERVO_2_MAX_POS - TurretConfig.SERVO_2_MIN_POS);
        return (travel1 - travel2) * TurretConfig.TUNER_TRAVEL_DEG;
    }

    private static double position(Servo servo) {
        return servo == null ? Double.NaN : servo.getPosition();
    }

    /** The pulse is the same number for every test, whatever PWM range or direction the test uses. */
    private static double pulseUs(Servo servo) {
        if (servo == null) return Double.NaN;
        double forward = servo.getDirection() == Servo.Direction.REVERSE ? 1 - servo.getPosition() : servo.getPosition();
        PwmControl.PwmRange range = pwmRange(servo);
        return range.usPulseLower + forward * (range.usPulseUpper - range.usPulseLower);
    }

    private static PwmControl.PwmRange pwmRange(Servo servo) {
        return servo instanceof PwmControl ? ((PwmControl) servo).getPwmRange() : PwmControl.PwmRange.defaultRange;
    }

    private static boolean isOn(Servo servo) {
        return servo instanceof PwmControl && ((PwmControl) servo).isPwmEnabled();
    }
}
