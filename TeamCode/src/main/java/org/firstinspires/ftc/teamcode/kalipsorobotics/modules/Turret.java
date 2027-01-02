package org.firstinspires.ftc.teamcode.kalipsorobotics.modules;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Two servos, "turret1" and "turret2", turn the turret through the same gear (see TurretConfig), so every move goes
 * to both. turret2 stays off while TurretConfig.SERVO_2_ZERO is NaN. There is no encoder, so the
 * angle we report is the last one we commanded. Servos wrapped in KServo the same way Stopper does.
 *
 * Angle convention (same as last year's motor turret): 0 = straight ahead, positive turns
 * the same way as a positive robot heading theta (aim angle - robot heading).
 */
public class Turret {
    public static final String TAG = "Robot_Turret";

    private static Turret single_instance = null;

    private OpModeUtilities opModeUtilities;

    private KServo turretServo;
    private KServo turret2Servo; // null = turret2 is not used

    // volatile: the SOTM thread moves the turret, the main loop and the vision thread read these
    private volatile double commandedDeg = 0;
    private volatile boolean isClamped = false;
    // KServo restarts its estimate on every re-target, so a tiny re-target would hide a big swing still in progress.
    private volatile double busyUntilMs = 0;
    // Where the turret should really be: it follows commandedDeg at SOTMConfig.GUARD_TURRET_SPEED_DEG_S. Guarded by lagLock.
    private final Object lagLock = new Object();
    private double estimatedDeg = 0;
    private long estimatedNanos = System.nanoTime();

    private Turret(OpModeUtilities opModeUtilities) {
        resetHardwareMap(opModeUtilities, this);
        setAngleDeg(0);
    }

    /** Direct-injection constructor, for a servo you have already pulled out of the hardware map (unit tests). */
    Turret(KServo turretServo) {
        this(turretServo, null);
    }

    /** Same, with both servos (unit tests). */
    Turret(KServo turretServo, KServo turret2Servo) {
        this.turretServo = turretServo;
        this.turret2Servo = turret2Servo;
        setAngleDeg(0);
    }

    public static synchronized Turret getInstance(OpModeUtilities opModeUtilities) {
        if (single_instance == null) {
            single_instance = new Turret(opModeUtilities);
        } else {
            resetHardwareMap(opModeUtilities, single_instance);
        }
        return single_instance;
    }

    public static void setInstanceNull() {
        single_instance = null;
    }

    private static void resetHardwareMap(OpModeUtilities opModeUtilities, Turret turret) {
        turret.opModeUtilities = opModeUtilities;
        turret.turretServo = findServo(opModeUtilities, "turret1", TurretConfig.SERVO_ZERO_POS);
        turret.turret2Servo = TurretConfig.USE_SERVO_2
                ? findServo(opModeUtilities, "turret2", TurretConfig.SERVO_2_ZERO_POS)
                : null;
    }

    private static KServo findServo(OpModeUtilities opModeUtilities, String name, double zeroPos) {
        Servo servo = opModeUtilities.getHardwareMap().servo.get(name);
        setPwmRange(servo);
        return new KServo(servo, KServo.AXON_MAX_SPEED_DEG_PER_SEC, // TODO-measure: servo model not chosen yet
                TurretConfig.SERVO_RANGE_DEG, zeroPos, false);
    }

    /**
     * The one PWM range for turret1 and turret2. Every OpMode that moves them must call this first: the hub keeps the last
     * range until the robot restarts, so without it the same number can mean two different places.
     * REV hubs default to 600-2400 us, which only reaches 90% of the Axon's range and breaks SERVO_RANGE_DEG.
     */
    public static void setPwmRange(Servo servo) {
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
    }

    public OpModeUtilities getOpModeUtilities() {
        return opModeUtilities;
    }

    public void setAngleRad(double turretRad) {
        setAngleDeg(Math.toDegrees(turretRad));
    }

    /** Points the turret, clamped to the reachable range. Logs a fault once each time a target goes out of range. */
    public void setAngleDeg(double turretDeg) {
        double clampedDeg = clampTurretDeg(turretDeg);
        boolean wasClamped = isClamped;
        isClamped = clampedDeg != turretDeg;
        if (isClamped && !wasClamped) {
            KLog.e(TAG, String.format("event=clamp requestedDeg=%.1f limitDeg=%.1f", turretDeg, clampedDeg));
        } else if (!isClamped && wasClamped) {
            KLog.d(TAG, () -> String.format("event=inRange targetDeg=%.1f", clampedDeg));
        }
        synchronized (lagLock) {
            // Up to now it followed the old command. Only the shot guard reads it; turned on later, it starts at the command
            if (SOTMConfig.stopSpray && SOTM.isEnabled()) advanceEstimate(System.nanoTime());
            commandedDeg = clampedDeg;
        }
        double servoPos = servoPosFromTurretDeg(clampedDeg);
        boolean changed = Math.abs(servoPos - turretServo.getPosition()) > 1e-6;
        busyUntilMs = Math.max(busyUntilMs, System.currentTimeMillis() + turretServo.estimateFinishTimeMs(turretServo.getPosition(), servoPos));
        turretServo.setTargetPosition(servoPos);
        if (turret2Servo != null) {
            turret2Servo.setPosition(servo2PosFromTurretDeg(clampedDeg)); // the same angle from its own zero
        }
        turnOn(turretServo);
        turnOn(turret2Servo);
        if (changed && KLog.isDebug()) { // only on change: every loop floods logcat and evicts the init logs
            KLog.d(TAG, () -> String.format("targetDeg=%.2f servoPos=%.4f servo2Pos=%.4f", clampedDeg, servoPos,
                    turret2Servo == null ? Double.NaN : servo2PosFromTurretDeg(clampedDeg)));
        }
    }

    /**
     * Servo signals are off at the start of every OpMode and only a new position turns them on. A position the hub
     * already holds from the last OpMode is skipped, which would leave a servo limp. Call after setting the position.
     */
    private static void turnOn(KServo servo) {
        if (servo != null && servo.getServo() instanceof PwmControl) {
            ((PwmControl) servo.getServo()).setPwmEnable();
        }
    }

    /** Last commanded angle after clamping (no encoder). */
    public double getAngleDeg() {
        return commandedDeg;
    }

    public double getAngleRad() {
        return Math.toRadians(commandedDeg);
    }

    /** True if the last target was outside the reachable range and got clamped. */
    public boolean isClamped() {
        return isClamped;
    }

    /** True while the servo is still within its estimated travel time, covering every target since it last settled. */
    public boolean isMoving() {
        return System.currentTimeMillis() < busyUntilMs;
    }

    /** How far the turret is behind its commanded angle, degrees. An estimate (no encoder): a slipping turret does not show. */
    public double getLagDeg() {
        return lagDegAt(System.nanoTime());
    }

    double lagDegAt(long nanos) {
        synchronized (lagLock) {
            advanceEstimate(nanos);
            return Math.abs(commandedDeg - estimatedDeg);
        }
    }

    /** Where the turret should really be right now, degrees: it follows the command at GUARD_TURRET_SPEED_DEG_S. Not measured. */
    public double getEstimatedAngleDeg() {
        synchronized (lagLock) {
            advanceEstimate(System.nanoTime());
            return estimatedDeg;
        }
    }

    private void advanceEstimate(long nanos) {
        double maxStepDeg = SOTMConfig.GUARD_TURRET_SPEED_DEG_S * Math.max(0, nanos - estimatedNanos) / 1e9;
        estimatedDeg += MathFunctions.clamp(commandedDeg - estimatedDeg, -maxStepDeg, maxStepDeg);
        estimatedNanos = nanos;
    }

    /** A servo holds its last position; nothing to do. */
    public void stop() {
    }

    /** Field position of the turret pivot (where the ball leaves) for a robot pose. */
    public static Point launcherPoint(Position robot) {
        return new Position(TurretConfig.ROBOT_REL_TURRET_POINT.getX(), TurretConfig.ROBOT_REL_TURRET_POINT.getY(), 0)
                .toNewFrame(robot).toPoint();
    }

    public static double clampTurretDeg(double turretDeg) {
        return MathFunctions.clamp(turretDeg, TurretConfig.MIN_TURRET_DEG, TurretConfig.MAX_TURRET_DEG);
    }

    /**
     * Turret angle that points at headingDeg (any wrap, e.g. -270 = 90), turning the short way from currentDeg unless
     * that would cross a hard stop, then the long way. In the dead zone it stops at the nearest end.
     */
    public static double reachableDegFor(double currentDeg, double headingDeg) {
        return clampTurretDeg(unclampedDegFor(currentDeg, headingDeg));
    }

    /**
     * reachableDegFor before the clamp: in the dead zone this is the angle just past the end the turret stops at, so
     * "this minus the turret's angle" is how far off the aim really is.
     */
    public static double unclampedDegFor(double currentDeg, double headingDeg) {
        final double EPS = 1e-6; // angleWrapDeg goes through radians, so 180 can come back as 180.0000000001
        final double SWITCH_ENDS_DEG = 10; // in the middle of the dead zone, don't swing back and forth between the ends
        double shortWay = currentDeg + MathFunctions.angleWrapDeg(headingDeg - currentDeg);
        double longWay = shortWay - Math.signum(shortWay - currentDeg) * 360;
        double shortMissDeg = Math.abs(shortWay - clampTurretDeg(shortWay));
        double longMissDeg = Math.abs(longWay - clampTurretDeg(longWay));
        if (shortMissDeg <= EPS) return clampTurretDeg(shortWay);
        if (longMissDeg <= EPS) return clampTurretDeg(longWay);
        return longMissDeg + SWITCH_ENDS_DEG < shortMissDeg ? longWay : shortWay;
    }

    public static double servoPosFromTurretDeg(double turretDeg) {
        double servoDeg = turretDeg / TurretConfig.TURRET_DEG_PER_SERVO_DEG;
        return KServo.clampServoPos(TurretConfig.SERVO_ZERO_POS + TurretConfig.SERVO_DIRECTION * servoDeg / TurretConfig.SERVO_RANGE_DEG);
    }

    /** servoPosFromTurretDeg for turret2: the same number of degrees from turret2's own zero (same gears). */
    public static double servo2PosFromTurretDeg(double turretDeg) {
        double servoDeg = turretDeg / TurretConfig.TURRET_DEG_PER_SERVO_DEG;
        return KServo.clampServoPos(TurretConfig.SERVO_2_ZERO_POS + TurretConfig.SERVO_2_DIRECTION * servoDeg / TurretConfig.SERVO_RANGE_DEG);
    }

    public static double turretDegFromServoPos(double servoPos) {
        double servoDeg = (servoPos - TurretConfig.SERVO_ZERO_POS) * TurretConfig.SERVO_RANGE_DEG / TurretConfig.SERVO_DIRECTION;
        return servoDeg * TurretConfig.TURRET_DEG_PER_SERVO_DEG;
    }
}
