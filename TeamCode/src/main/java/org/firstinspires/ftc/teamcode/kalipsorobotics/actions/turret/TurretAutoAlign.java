package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.DoneStateAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OdometryConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.TurretAimingOffsetConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.TurretAimingOffsetLookup;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

/**
 * Points the turret at a field point on every update. Used by auto and TeleOp.
 * Target: a fixed point (constructor or setTargetPoint), or null = SharedData.getTargetPoint() (the Hive Cell on
 * the robot's end of the Hive). RUN_USING_ODOMETRY aims; STOP leaves the turret where it is and counts as aligned.
 */
public class TurretAutoAlign extends Action {
    public static final String TAG = "Shooting_TurretAlign";

    private final OpModeUtilities opModeUtilities;
    private final Turret turret;
    // volatile: in TeleOp the SOTM thread updates this while the main loop reads and sets it
    private volatile TurretRunMode turretRunMode = TurretRunMode.RUN_USING_ODOMETRY;
    private volatile Point targetPoint; // null = follow SharedData.getTargetPoint()
    private volatile double targetAngleRad = 0;
    private volatile double toleranceDeg = 1.5; // TODO-measure
    private volatile boolean isWithinRange = false;
    private final AimLog aimLog;
    private volatile Point checkedTarget = null; // what isWithinRange was worked out for, null while stopped
    private volatile double deltaAngleDeg;
    private volatile double maxJumpDeg = Double.POSITIVE_INFINITY; // see setMaxJumpDeg

    /** Aims at SharedData.getTargetPoint(), the Hive Cell on the robot's end of the Hive. */
    public TurretAutoAlign(OpModeUtilities opModeUtilities, Turret turret) {
        this(opModeUtilities, turret, null);
    }

    /** Aims at a fixed field point (our alliance's own frame); null = SharedData.getTargetPoint(). */
    public TurretAutoAlign(OpModeUtilities opModeUtilities, Turret turret, Point target) {
        this.opModeUtilities = opModeUtilities;
        this.turret = turret;
        this.dependentActions.add(new DoneStateAction());
        this.targetPoint = target;
        this.aimLog = new AimLog(opModeUtilities);
    }

    /** Aim at a different field point from the next update on; null = SharedData.getTargetPoint(). */
    public void setTargetPoint(Point target) {
        this.targetPoint = target;
    }

    /** The fixed point set with setTargetPoint, or null when following SharedData.getTargetPoint(). */
    public Point getFixedTargetPoint() {
        return targetPoint;
    }

    /** The point aimed at right now. */
    public Point getTargetPoint() {
        Point fixed = targetPoint;
        return fixed != null ? fixed : SharedData.getTargetPoint();
    }

    /** STOP: always true. RUN_USING_ODOMETRY: servo finished its estimated travel last loop, and the new target is within tolerance of where it is.
     *  False from a switch to another target until update() has aimed at it: the old target's answer must not let a shot go. */
    public boolean isWithinRange() {
        if (turretRunMode == TurretRunMode.STOP) return isWithinRange;
        Point checked = checkedTarget; // read before isWithinRange, which is written first
        // By distance: autos pass new Points for the same Cell.
        return checked != null && MathFunctions.distance(checked, getTargetPoint()) < 1 && isWithinRange;
    }

    /** isWithinRange(), but false while stopped. For the shot log. */
    public boolean isAimedAtTarget() {
        return turretRunMode != TurretRunMode.STOP && isWithinRange();
    }

    public Turret getTurret() {
        return turret;
    }

    /** Stop aiming; the turret stays where it is until setTurretRunMode(RUN_USING_ODOMETRY). */
    public void stop() {
        setTurretRunMode(TurretRunMode.STOP);
    }

    public void setTurretRunMode(TurretRunMode turretRunMode) {
        if (this.turretRunMode == turretRunMode) {
            return; // TeleOp calls this every loop: don't wait for the SOTM thread's servo write
        }
        synchronized (this) {
            TurretRunMode prevMode = this.turretRunMode;
            this.turretRunMode = turretRunMode;
            KLog.d(TAG, () -> "event=mode from=" + prevMode + " to=" + turretRunMode);
            update();
        }
    }

    public TurretRunMode getTurretRunMode() {
        return turretRunMode;
    }

    @Override
    protected synchronized void update() {
        if (!opModeUtilities.getOpMode().opModeIsActive() && !opModeUtilities.getOpMode().opModeInInit()) {
            turret.stop();
            return;
        }
        if (!hasStarted) {
            hasStarted = true;
            KLog.d(TAG, () -> "event=start mode=" + turretRunMode + " offsetDeg=" + TurretConfig.TURRET_OFFSET_DEG);
        }

        boolean logging = OdometryConfig.AIM_LOG && opModeUtilities.getOpMode().isStarted();
        double turretDeg = logging ? turret.getEstimatedAngleDeg() : 0; // before this update moves it
        switch (turretRunMode) {
            case STOP:
                turret.stop();
                checkedTarget = null;
                isWithinRange = true;
                break;
            case RUN_USING_ODOMETRY:
                alignToTarget();
                break;
        }
        if (logging) {
            aimLog.record(System.currentTimeMillis(), SharedData.getOdometryWheelIMUPosition(), SharedData.getPredictedPosition(),
                    SharedData.getShooterTargetRPS(), SharedData.getShooterRPS(), Math.toDegrees(targetAngleRad), turretDeg,
                    turretRunMode == TurretRunMode.RUN_USING_ODOMETRY, SOTM.usableSolution() != null);
        }
    }

    private void alignToTarget() {
        Point target = getTargetPoint();
        // Copy, not peek: odometry runs on its own thread and rewrites the shared pose field by field, so a peeked
        // pose can mix x/y from one sample with theta from the next (worst while spinning), and the log lambda
        // below could print a different pose than the one the aim used.
        // Predicted while OdometryConfig.USE_PREDICTED_POSE is on.
        Position pose = SharedData.getAimPosition();
        double offsetDeg = TurretConfig.TURRET_OFFSET_DEG + bearingTurretOffsetDeg(target, pose.toPoint());
        targetAngleRad = calculateTargetAngleRad(target, pose, offsetDeg);
        SOTM.Solution sotm = SOTM.usableSolution();
        // SOTM only solves for a Hive Cell; any other target keeps the static aim.
        boolean usedSotm = sotm != null && MathFunctions.distance(target, SOTMConfig.GOALS[sotm.goalIndex]) < 1;
        if (usedSotm) {
            targetAngleRad = calculateTargetAngleRad(sotm.aimHeadingRad, sotm.releaseHeadingRad, offsetDeg);
        }
        // The aim is wrapped to +-180, but the turret's travel may not be centered on 0 (see TurretConfig.MIN/MAX_TURRET_DEG):
        // 100 deg left may only be reachable as 260. In the dead zone this stays past the end, so the turret is not aligned.
        targetAngleRad = Math.toRadians(Turret.unclampedDegFor(turret.getAngleDeg(), Math.toDegrees(targetAngleRad)));
        logAimTrace(target, pose, usedSotm);

        // No encoder: the turret is where we last commanded it once its estimated travel is over.
        boolean wasMoving = turret.isMoving();
        deltaAngleDeg = Math.toDegrees(targetAngleRad) - turret.getAngleDeg();
        if (Math.abs(deltaAngleDeg) <= maxJumpDeg) {
            turret.setAngleRad(targetAngleRad);
        }

        boolean wasWithinRange = isWithinRange;
        isWithinRange = !wasMoving && Math.abs(deltaAngleDeg) < Math.abs(toleranceDeg);
        checkedTarget = target; // after isWithinRange: whoever sees the new target sees its answer
        if (isWithinRange != wasWithinRange) {
            KLog.d(TAG, () -> String.format("event=%s targetDeg=%.1f deltaDeg=%.1f",
                    isWithinRange ? "aligned" : "notAligned", Math.toDegrees(targetAngleRad), deltaAngleDeg));
        }
    }

    private Point lastTraceTarget = null;
    private double lastTraceDeg = Double.NaN;
    private double lastTraceOffsetDeg = Double.NaN;
    private double lastWrapDeg = Double.NaN;

    /**
     * Every input of the aim, one line, so a bad aim can be recomputed by hand from logcat. Logged on a target or trim
     * change, or when the angle moves more than 0.5 deg (not every loop).
     * turretDeg = centerDeg - headingDeg + offsetDeg, +-360 to fit the turret's travel.
     */
    private void logAimTrace(Point target, Position pose, boolean usedSotm) {
        double deg = Math.toDegrees(targetAngleRad);
        double offsetDeg = TurretConfig.TURRET_OFFSET_DEG;
        boolean changed = target != lastTraceTarget || offsetDeg != lastTraceOffsetDeg
                || Double.isNaN(lastTraceDeg) || Math.abs(deg - lastTraceDeg) > 0.5;
        if (!changed) return;
        lastTraceTarget = target;
        lastTraceDeg = deg;
        lastTraceOffsetDeg = offsetDeg;
        boolean predicted = SharedData.getPredictedPosition() != null;
        KLog.d(TAG, () -> {
            Point pivot = Turret.launcherPoint(pose);
            String cell = MathFunctions.distance(target, ShooterConfig.TARGET_POINT_1) < 1e-6 ? "A"
                    : MathFunctions.distance(target, ShooterConfig.TARGET_POINT_2) < 1e-6 ? "B" : "other";
            double centerDeg = Math.toDegrees(Math.atan2(target.getY() - pivot.getY(), target.getX() - pivot.getX()));
            double distMm = pivot.distanceTo(target);
            // Sideways miss at the target for 1 deg of turret error: converts "off by N inches" into degrees.
            double inPerDeg = distMm * Math.tan(Math.toRadians(1)) / 25.4;
            double servoPos = Turret.servoPosFromTurretDeg(Turret.clampTurretDeg(deg));
            return String.format("event=aimTrace cell=%s targetX=%.1f targetY=%.1f poseX=%.1f poseY=%.1f headingDeg=%.2f"
                            + " pivotX=%.1f pivotY=%.1f bearingDeg=%.1f centerDeg=%.2f distMm=%.0f inPerDeg=%.2f"
                            + " offsetDeg=%.1f bearingOffsetDeg=%.2f sotm=%b predicted=%b turretDeg=%.2f servoPos=%.4f servoBackDeg=%.2f clamped=%b",
                    cell, target.getX(), target.getY(), pose.getX(), pose.getY(), Math.toDegrees(pose.getTheta()),
                    pivot.getX(), pivot.getY(), hiveBearingDeg(target, pose.toPoint()),
                    centerDeg, distMm, inPerDeg, offsetDeg, bearingTurretOffsetDeg(target, pose.toPoint()), usedSotm, predicted, deg,
                    servoPos, Turret.turretDegFromServoPos(servoPos), Turret.clampTurretDeg(deg) != deg);
        });
        // The target crossed the dead zone, so the turret swings the long way round to the other side.
        if (!Double.isNaN(lastWrapDeg) && Math.abs(deg - lastWrapDeg) > 180) {
            double fromDeg = lastWrapDeg;
            KLog.d(TAG, () -> String.format("event=wrapFlip fromDeg=%.2f toDeg=%.2f headingDeg=%.2f",
                    fromDeg, deg, Math.toDegrees(pose.getTheta())));
        }
        lastWrapDeg = deg;
    }

    /** Robot's angle off the Cell's outward centerline, degrees: 0 = straight out, - = near (low-x) side, + = far side. */
    public static double hiveBearingDeg(Point cell, Point robot) {
        return Math.toDegrees(Math.atan2(robot.getX() - cell.getX(), (robot.getY() - cell.getY()) * faceSign(cell)));
    }

    /** +1 for Cell A (opens toward +y), -1 for Cell B (opens toward -y). */
    private static int faceSign(Point cell) {
        return cell.getY() >= FieldConfig.FIELD_MM / 2 ? 1 : -1;
    }

    /**
     * Turret trim, degrees, from TurretAimingOffsetConfig: aims as if the robot stood at (bearing + extraBearingDeg)
     * off the Cell's centerline. 0 for a target that is not a Hive Cell.
     * Moving the robot +1 deg of bearing turns the field aim -1 deg on Cell A's face and +1 deg on Cell B's.
     */
    public static double bearingTurretOffsetDeg(Point target, Point robot) {
        if (!TurretAimingOffsetConfig.ENABLED) return 0;
        boolean isCell = false;
        for (Point goal : SOTMConfig.GOALS) isCell |= MathFunctions.distance(target, goal) < 1;
        if (!isCell) return 0;
        return -faceSign(target) * TurretAimingOffsetLookup.extraBearingDeg(hiveBearingDeg(target, robot));
    }

    /** Aims from the turret pivot (where the ball leaves), same as SOTM, not the robot center. */
    public static double calculateTargetAngleRad(Point targetPoint, Position currentPosition, double offsetDeg) {
        Point launcher = Turret.launcherPoint(currentPosition);
        double angleTargetRadian = Math.atan2(targetPoint.getY() - launcher.getY(), targetPoint.getX() - launcher.getX());
        return calculateTargetAngleRad(angleTargetRadian, currentPosition.getTheta(), offsetDeg);
    }

    /** Field aim angle and robot heading to turret angle: (aim - heading + trim), wrapped. */
    public static double calculateTargetAngleRad(double aimRad, double headingRad, double offsetDeg) {
        return MathFunctions.angleWrapRad(aimRad - headingRad + Math.toRadians(offsetDeg));
    }

    /** The field point actually aimed at with a trim: the target swung around the turret pivot by offsetDeg, same distance. */
    public static Point offsetTargetPoint(Point target, Position currentPosition, double offsetDeg) {
        Point launcher = Turret.launcherPoint(currentPosition);
        double aimRad = Math.atan2(target.getY() - launcher.getY(), target.getX() - launcher.getX()) + Math.toRadians(offsetDeg);
        double distance = launcher.distanceTo(target);
        return new Point(launcher.getX() + distance * Math.cos(aimRad), launcher.getY() + distance * Math.sin(aimRad));
    }

    public double getTargetAngleRad() {
        return targetAngleRad;
    }

    public void setToleranceDeg(double newToleranceDeg) {
        toleranceDeg = newToleranceDeg;
    }

    /**
     * A target further than this from the turret's angle is not followed: the turret stays put and getDeltaAngleDeg() shows
     * the gap. For while balls feed, since a swing cannot be called back once the servo has it. Infinity = always follow.
     */
    public void setMaxJumpDeg(double maxJumpDeg) {
        this.maxJumpDeg = maxJumpDeg;
    }

    /** Target angle minus where the turret was last commanded (includes any clamp shortfall). */
    public double getDeltaAngleDeg() {
        return deltaAngleDeg;
    }
}
