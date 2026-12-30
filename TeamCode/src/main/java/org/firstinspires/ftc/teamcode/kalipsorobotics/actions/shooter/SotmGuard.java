package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.SOTMConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;

/**
 * Keeps driver shots from spraying while SOTM is on. The turret has to track during those, so the rule is not "still" but
 * "on its target, and not about to hit an end of its travel" (there it swings all the way round). Same rule before and
 * during the feed. Settings: SOTMConfig, "Shot guard". Auto fire has its own gate (AutoFireGate).
 */
public class SotmGuard {
    private SotmGuard() {
    }

    /** How fast the turret must turn on the robot to stay on the target, deg/s. Velocities in mm/ms and rad/ms (PositionHistory.Motion). */
    public static double turretRateDegS(Position pose, Point target, double vx, double vy, double omega) {
        Point pivot = Turret.launcherPoint(pose);
        double rx = target.getX() - pivot.getX(), ry = target.getY() - pivot.getY();
        double bearingRate = (ry * vx - rx * vy) / (rx * rx + ry * ry);
        return Math.toDegrees(bearingRate - omega) * 1000;
    }

    /**
     * Null = balls may leave, else why not. lagDeg = Turret.getLagDeg(), deltaDeg = TurretAutoAlign.getDeltaAngleDeg(),
     * cutOffMs = how long the stopper needs to shut, so the wrap is seen that much ahead.
     */
    public static String sprayRisk(double turretDeg, double rateDegS, double lagDeg, double deltaDeg, double cutOffMs) {
        if (Math.max(lagDeg, Math.abs(deltaDeg)) > SOTMConfig.GUARD_MAX_ERROR_DEG) return "turret swinging";
        double soonDeg = turretDeg + rateDegS * cutOffMs / 1000;
        if (Math.min(turretDeg, soonDeg) < TurretConfig.MIN_TURRET_DEG + SOTMConfig.GUARD_WRAP_MARGIN_DEG
                || Math.max(turretDeg, soonDeg) > TurretConfig.MAX_TURRET_DEG - SOTMConfig.GUARD_WRAP_MARGIN_DEG) return "turret near wrap";
        return null;
    }
}
