package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.DoneStateAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.SOTMConfig;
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
 * A Hive Cell target is aimed at its bearing-slid point (hiveAimPoint, ShooterConfig AIM_*) unless SOTM has a solution;
 * getTargetPoint() still returns the Cell center, so Cell identity checks and distance / RPS are unchanged.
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
        SOTM.Solution sotm = SOTM.usableSolution();
        // SOTM only solves for a Hive Cell; any other target (a pass) keeps the static aim.
        if (sotm != null && MathFunctions.distance(target, SOTMConfig.GOALS[sotm.goalIndex]) < 1) {
            targetAngleRad = calculateTargetAngleRad(sotm.aimHeadingRad, sotm.releaseHeadingRad, TurretConfig.TURRET_OFFSET_DEG);
        }

        // No encoder: the turret is where we last commanded it once its estimated travel is over.
        boolean wasMoving = turret.isMoving();
        deltaAngleDeg = Math.toDegrees(targetAngleRad) - turret.getAngleDeg();
        turret.setAngleRad(targetAngleRad);

        boolean wasWithinRange = isWithinRange;
        isWithinRange = !wasMoving && Math.abs(deltaAngleDeg) < Math.abs(toleranceDeg);
        if (isWithinRange != wasWithinRange) {
            KLog.d(TAG, () -> String.format("event=%s targetDeg=%.1f deltaDeg=%.1f aimDxMm=%.1f",
                    isWithinRange ? "aligned" : "notAligned", Math.toDegrees(targetAngleRad), deltaAngleDeg, aim.getX() - target.getX()));
        }
    }

    /**
     * A Hive Cell target (exactly TARGET_POINT_1 / _2, copies included) becomes its slid aim point (ShooterConfig AIM_*);
     * any other target (a pass, a hand-shifted or already-slid point) is returned unchanged, so a slide is never applied
     * twice. robot = robot center, alliance frame.
     */
    public static Point hiveAimPoint(Point target, Point robot) {
        boolean cellA = MathFunctions.distance(target, ShooterConfig.TARGET_POINT_1) < 1e-6;
        if (!cellA && MathFunctions.distance(target, ShooterConfig.TARGET_POINT_2) >= 1e-6) return target;
        double x = cellA
                ? hiveAimX(robot, target, 1, ShooterConfig.AIM_A_LOW_DX_MM, ShooterConfig.AIM_A_HIGH_DX_MM)
                : hiveAimX(robot, target, -1, ShooterConfig.AIM_B_LOW_DX_MM, ShooterConfig.AIM_B_HIGH_DX_MM);
        return new Point(x, target.getY());
    }

    /**
     * Aim x for a Hive Cell: slides from the center by lowDx / highDx as the robot's bearing from the Cell goes from 0
     * (straight out of the opening) to AIM_CORNER_LOW_DEG / AIM_CORNER_HIGH_DEG, linear, held past the corner, and
     * capped at +-AIM_MAX_DX_MM. faceSign = +1 for Cell A (opening faces +y), -1 for Cell B (faces -y).
     */
    public static double hiveAimX(Point robot, Point cell, int faceSign, double lowDx, double highDx) {
        double bearingDeg = Math.toDegrees(Math.atan2(robot.getX() - cell.getX(), (robot.getY() - cell.getY()) * faceSign));
        double t = bearingDeg <= 0 ? bearingDeg / ShooterConfig.AIM_CORNER_LOW_DEG : bearingDeg / ShooterConfig.AIM_CORNER_HIGH_DEG;
        double dx = (bearingDeg <= 0 ? lowDx : highDx) * MathFunctions.clamp(t, 0, 1);
        return cell.getX() + MathFunctions.clamp(dx, -ShooterConfig.AIM_MAX_DX_MM, ShooterConfig.AIM_MAX_DX_MM);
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
