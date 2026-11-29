package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.DoneStateAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

/**
 * Points the turret at a field point on every update. Used by auto and TeleOp.
 * Target: a fixed point (constructor or setTargetPoint), or null = SharedData.getTargetPoint() (the Hive Cell on
 * the robot's end of the Hive). RUN_USING_ODOMETRY aims; STOP leaves the turret where it is and counts as aligned.
 * A Hive Cell target is aimed at its bearing-interpolated aim point (hiveAimPoint, ShooterConfig AIM_OFFSET_*); SOTM turns
 * by the same angle. getTargetPoint() stays the Cell center, so Cell checks and distance / RPS are unchanged.
 */
public class TurretAutoAlign extends Action {
    public static final String TAG = "Shooting_TurretAlign";

    private final OpModeUtilities opModeUtilities;
    private final Turret turret;
    private TurretRunMode turretRunMode = TurretRunMode.RUN_USING_ODOMETRY;
    private Point targetPoint; // null = follow SharedData.getTargetPoint()
    private double targetAngleRad = 0;
    private double toleranceDeg = 1.5; // TODO-measure
    private boolean isWithinRange = false;
    private double deltaAngleDeg;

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
        return targetPoint != null ? targetPoint : SharedData.getTargetPoint();
    }

    /** STOP: always true. RUN_USING_ODOMETRY: servo finished its estimated travel last loop, and the new target is within tolerance of where it is. */
    public boolean isWithinRange() {
        return isWithinRange;
    }

    public Turret getTurret() {
        return turret;
    }

    /** Stop aiming; the turret stays where it is until setTurretRunMode(RUN_USING_ODOMETRY). */
    public void stop() {
        setTurretRunMode(TurretRunMode.STOP);
    }

    public void setTurretRunMode(TurretRunMode turretRunMode) {
        TurretRunMode prevMode = this.turretRunMode;
        this.turretRunMode = turretRunMode;
        if (prevMode != turretRunMode) {
            KLog.d(TAG, () -> "event=mode from=" + prevMode + " to=" + turretRunMode);
            update();
        }
    }

    public TurretRunMode getTurretRunMode() {
        return turretRunMode;
    }

    @Override
    protected void update() {
        if (!opModeUtilities.getOpMode().opModeIsActive() && !opModeUtilities.getOpMode().opModeInInit()) {
            turret.stop();
            return;
        }
        if (!hasStarted) {
            hasStarted = true;
            KLog.d(TAG, () -> "event=start mode=" + turretRunMode + " offsetDeg=" + TurretConfig.TURRET_OFFSET_DEG);
        }

        switch (turretRunMode) {
            case STOP:
                turret.stop();
                isWithinRange = true;
                break;
            case RUN_USING_ODOMETRY:
                alignToTarget();
                break;
        }
    }

    private void alignToTarget() {
        Point target = getTargetPoint();
        Position pose = SharedData.peekOdometryWheelIMUPosition();
        Point aim = hiveAimPoint(target, pose.toPoint());
        targetAngleRad = calculateTargetAngleRad(aim, pose, TurretConfig.TURRET_OFFSET_DEG);
        double correctionDeg = hiveAimCorrectionDeg(target, pose);
        SOTM.Solution sotm = SOTM.usableSolution();
        // SOTM only solves for a Hive Cell (at its center); it turns by the same angle the aim point adds.
        boolean usedSotm = sotm != null && MathFunctions.distance(target, SOTMConfig.GOALS[sotm.goalIndex]) < 1;
        if (usedSotm) {
            targetAngleRad = calculateTargetAngleRad(sotm.aimHeadingRad, sotm.releaseHeadingRad, TurretConfig.TURRET_OFFSET_DEG + correctionDeg);
        }
        logAimTrace(target, pose, aim, correctionDeg, usedSotm);

        // No encoder: the turret is where we last commanded it once its estimated travel is over.
        boolean wasMoving = turret.isMoving();
        deltaAngleDeg = Math.toDegrees(targetAngleRad) - turret.getAngleDeg();
        turret.setAngleRad(targetAngleRad);

        boolean wasWithinRange = isWithinRange;
        isWithinRange = !wasMoving && Math.abs(deltaAngleDeg) < Math.abs(toleranceDeg);
        if (isWithinRange != wasWithinRange) {
            KLog.d(TAG, () -> String.format("event=%s targetDeg=%.1f deltaDeg=%.1f hiveCorrectionDeg=%.2f",
                    isWithinRange ? "aligned" : "notAligned", Math.toDegrees(targetAngleRad), deltaAngleDeg, correctionDeg));
        }
    }

    private Point lastTraceTarget = null;
    private double lastTraceDeg = Double.NaN;
    private double lastTraceOffsetDeg = Double.NaN;

    /**
     * Every input of the aim, one line, so a bad aim can be recomputed by hand from logcat. Logged on a target or trim
     * change, or when the angle moves more than 0.5 deg (not every loop).
     * turretDeg = wrap(fieldAimDeg - headingDeg + offsetDeg); fieldAimDeg = centerDeg + hiveCorrectionDeg.
     */
    private void logAimTrace(Point target, Position pose, Point aim, double correctionDeg, boolean usedSotm) {
        double deg = Math.toDegrees(targetAngleRad);
        double offsetDeg = TurretConfig.TURRET_OFFSET_DEG;
        boolean changed = target != lastTraceTarget || offsetDeg != lastTraceOffsetDeg
                || Double.isNaN(lastTraceDeg) || Math.abs(deg - lastTraceDeg) > 0.5;
        if (!changed) return;
        lastTraceTarget = target;
        lastTraceDeg = deg;
        lastTraceOffsetDeg = offsetDeg;
        KLog.d(TAG, () -> {
            Point pivot = Turret.launcherPoint(pose);
            String cell = MathFunctions.distance(target, ShooterConfig.TARGET_POINT_1) < 1e-6 ? "A"
                    : MathFunctions.distance(target, ShooterConfig.TARGET_POINT_2) < 1e-6 ? "B" : "other";
            double centerDeg = Math.toDegrees(Math.atan2(target.getY() - pivot.getY(), target.getX() - pivot.getX()));
            return String.format("event=aimTrace cell=%s targetX=%.1f targetY=%.1f poseX=%.1f poseY=%.1f headingDeg=%.2f"
                            + " pivotX=%.1f pivotY=%.1f bearingDeg=%.1f aimX=%.1f aimY=%.1f centerDeg=%.2f hiveCorrectionDeg=%.2f"
                            + " offsetDeg=%.1f sotm=%b turretDeg=%.2f servoPos=%.4f clamped=%b",
                    cell, target.getX(), target.getY(), pose.getX(), pose.getY(), Math.toDegrees(pose.getTheta()),
                    pivot.getX(), pivot.getY(), hiveBearingDeg(target, pose.toPoint()), aim.getX(), aim.getY(),
                    centerDeg, correctionDeg, offsetDeg, usedSotm, deg,
                    Turret.servoPosFromTurretDeg(Turret.clampTurretDeg(deg)), Turret.clampTurretDeg(deg) != deg);
        });
    }

    /**
     * The field point to aim at for a Hive Cell target (exactly TARGET_POINT_1 / _2, copies included): the Cell plus
     * ShooterConfig AIM_OFFSET_*, interpolated by the robot's bearing from that Cell (hiveBearingDeg), center offset to
     * near or far corner offset, held past the corner. Any other target (a pass) is returned unchanged.
     * robot = robot center, alliance frame.
     */
    public static Point hiveAimPoint(Point target, Point robot) {
        if (MathFunctions.distance(target, ShooterConfig.TARGET_POINT_1) >= 1e-6
                && MathFunctions.distance(target, ShooterConfig.TARGET_POINT_2) >= 1e-6) return target;
        Point offset = interpolateByBearing(hiveBearingDeg(target, robot),
                ShooterConfig.AIM_OFFSET_NEAR_CORNER, ShooterConfig.AIM_OFFSET_CENTER, ShooterConfig.AIM_OFFSET_FAR_CORNER);
        return new Point(target.getX() + offset.getX(), target.getY() + offset.getY());
    }

    /** Turret degrees from aiming at the Cell center to aiming at its hiveAimPoint, seen from the turret pivot. */
    public static double hiveAimCorrectionDeg(Point target, Position pose) {
        Point pivot = Turret.launcherPoint(pose);
        Point aim = hiveAimPoint(target, pose.toPoint());
        double toAim = Math.atan2(aim.getY() - pivot.getY(), aim.getX() - pivot.getX());
        double toCenter = Math.atan2(target.getY() - pivot.getY(), target.getX() - pivot.getX());
        return Math.toDegrees(MathFunctions.angleWrapRad(toAim - toCenter));
    }

    /** Robot's angle off the Cell's outward centerline, degrees: 0 = straight out, - = near (low-x) side, + = far side. */
    public static double hiveBearingDeg(Point cell, Point robot) {
        int faceSign = cell.getY() >= FieldConfig.FIELD_MM / 2 ? 1 : -1; // Cell A opens toward +y, B toward -y
        return Math.toDegrees(Math.atan2(robot.getX() - cell.getX(), (robot.getY() - cell.getY()) * faceSign));
    }

    /** center at bearing 0, linear to near / far at the corner bearings, held past them. */
    static Point interpolateByBearing(double bearingDeg, Point near, Point center, Point far) {
        boolean nearSide = bearingDeg <= 0;
        double t = MathFunctions.clamp(bearingDeg / (nearSide ? ShooterConfig.NEAR_CORNER_BEARING_DEG : ShooterConfig.FAR_CORNER_BEARING_DEG), 0, 1);
        Point corner = nearSide ? near : far;
        return new Point(center.getX() + t * (corner.getX() - center.getX()), center.getY() + t * (corner.getY() - center.getY()));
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

    /** Target angle minus where the turret was last commanded (includes any clamp shortfall). */
    public double getDeltaAngleDeg() {
        return deltaAngleDeg;
    }
}
