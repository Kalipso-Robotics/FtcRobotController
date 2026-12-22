package org.firstinspires.ftc.teamcode.kalipsorobotics.modules;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Two servos, "turret1" and "turret2", turn the turret through the same gear (see TurretConfig), so every move goes
 * to both. turret2 stays off until TurretConfig.SERVO_2_ZERO_POS is measured. There is no encoder, so the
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

    private double commandedDeg = 0;
    private boolean isClamped = false;
    // KServo restarts its estimate on every re-target, so a tiny re-target would hide a big swing still in progress.
    private double busyUntilMs = 0;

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
        // REV hubs default to 600-2400 us, which only reaches 90% of the Axon's range and breaks SERVO_RANGE_DEG.
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        return new KServo(servo, KServo.AXON_MAX_SPEED_DEG_PER_SEC, // TODO-measure: servo model not chosen yet
                TurretConfig.SERVO_RANGE_DEG, zeroPos, false);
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
        commandedDeg = clampedDeg;
        double servoPos = servoPosFromTurretDeg(clampedDeg);
        boolean changed = Math.abs(servoPos - turretServo.getPosition()) > 1e-6;
        busyUntilMs = Math.max(busyUntilMs, System.currentTimeMillis() + turretServo.estimateFinishTimeMs(turretServo.getPosition(), servoPos));
        turretServo.setTargetPosition(servoPos);
        if (turret2Servo != null) {
            turret2Servo.setPosition(servo2PosFromTurretDeg(clampedDeg)); // same amount as turret1, from its own zero
        }
        if (changed && KLog.isDebug()) { // only on change: every loop floods logcat and evicts the init logs
            KLog.d(TAG, () -> String.format("targetDeg=%.2f servoPos=%.4f", clampedDeg, servoPos));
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
     * that would cross a hard stop, then the long way. So "behind" is +180 from the right side and -180 from the left.
     */
    public static double reachableDegFor(double currentDeg, double headingDeg) {
        final double EPS = 1e-6; // angleWrapDeg goes through radians, so 180 can come back as 180.0000000001
        double shortWay = currentDeg + MathFunctions.angleWrapDeg(headingDeg - currentDeg);
        double longWay = shortWay - Math.signum(shortWay - currentDeg) * 360;
        for (double deg : new double[]{shortWay, longWay}) {
            if (deg >= TurretConfig.MIN_TURRET_DEG - EPS && deg <= TurretConfig.MAX_TURRET_DEG + EPS) {
                return clampTurretDeg(deg);
            }
        }
        return clampTurretDeg(shortWay); // heading is in the dead zone: get as close as the stop allows
    }

    public static double servoPosFromTurretDeg(double turretDeg) {
        double servoDeg = turretDeg / TurretConfig.TURRET_DEG_PER_SERVO_DEG;
        return KServo.clampServoPos(TurretConfig.SERVO_ZERO_POS + TurretConfig.SERVO_DIRECTION * servoDeg / TurretConfig.SERVO_RANGE_DEG);
    }

    /** servoPosFromTurretDeg for turret2: the same turn, measured from turret2's own zero. */
    public static double servo2PosFromTurretDeg(double turretDeg) {
        double servoDeg = turretDeg / TurretConfig.TURRET_DEG_PER_SERVO_DEG;
        return KServo.clampServoPos(TurretConfig.SERVO_2_ZERO_POS + TurretConfig.SERVO_2_DIRECTION * servoDeg / TurretConfig.SERVO_RANGE_DEG);
    }

    public static double turretDegFromServoPos(double servoPos) {
        double servoDeg = (servoPos - TurretConfig.SERVO_ZERO_POS) * TurretConfig.SERVO_RANGE_DEG / TurretConfig.SERVO_DIRECTION;
        return servoDeg * TurretConfig.TURRET_DEG_PER_SERVO_DEG;
    }
}
