package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret.TurretAutoAlign;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.AutoFireConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;

/**
 * Decides when TeleOp's auto fire may start a shot (startBlock) and when a running one must be cut off (continueBlock).
 * Both return null for "go", else the reason, for the driver's screen and the log. The limits to keep going are looser
 * than the ones to start. All limits are in AutoFireConfig.
 *
 * Zone, with a = FIELD_MM and depth = distance from the wall the Cell faces (Cell B: y, Cell A: a - y):
 * depth &gt; 0, between the two field diagonals, and the turret pivot on the wall's side of the line that touches the
 * MIN_DISTANCE_MM circle around the aim point (so never closer than that).
 */
public class AutoFireGate {
    private AutoFireGate() {
    }

    /** Inside the zone of this Cell, at least insetMm from every edge. */
    public static boolean inZone(Position pose, Point target, double insetMm) {
        double a = FieldConfig.FIELD_MM;
        double x = pose.getX();
        boolean cellA = target.getY() > a / 2;
        double depth = cellA ? a - pose.getY() : pose.getY();
        double pivotY = Turret.launcherPoint(pose).getY();
        double pivotToTargetDepth = cellA ? pivotY - target.getY() : target.getY() - pivotY;
        double diagonalInset = insetMm * Math.sqrt(2); // the diagonals are at 45 deg
        return depth > insetMm
                && depth < x - diagonalInset
                && depth < a - x - diagonalInset
                && pivotToTargetDepth > AutoFireConfig.MIN_DISTANCE_MM + insetMm;
    }

    /** Null = a shot may start. flywheelReady and turretAligned are ShooterRun's and TurretAutoAlign's isWithinRange(). */
    public static String startBlock(Position pose, Point target, double speedMmS, double spinDegS,
                                    double turretDeg, boolean turretAligned, boolean flywheelReady) {
        if (!inZone(pose, target, AutoFireConfig.START_INSET_MM)) return "outside zone";
        // !(a <= b), not a > b: NaN must block
        if (!(speedMmS <= AutoFireConfig.START_MAX_SPEED_MM_S)) return "driving";
        if (!(Math.abs(spinDegS) <= AutoFireConfig.START_MAX_SPIN_DEG_S)) return "spinning";
        if (!(turretDeg >= TurretConfig.MIN_TURRET_DEG + AutoFireConfig.WRAP_MARGIN_DEG
                && turretDeg <= TurretConfig.MAX_TURRET_DEG - AutoFireConfig.WRAP_MARGIN_DEG)) return "turret near wrap";
        if (!turretAligned) return "turret not aligned";
        if (!flywheelReady) return "flywheel RPS";
        return null;
    }

    /** Null = keep feeding. No RPS check: every ball drops the RPS. */
    public static String continueBlock(Position pose, Point target, double speedMmS, double spinDegS, double turretDeg) {
        if (!inZone(pose, target, 0)) return "left zone";
        if (!(speedMmS <= AutoFireConfig.STOP_MAX_SPEED_MM_S)) return "driving";
        if (!(Math.abs(spinDegS) <= AutoFireConfig.STOP_MAX_SPIN_DEG_S)) return "spinning";
        if (!(Math.abs(aimErrorDeg(pose, target, turretDeg)) <= AutoFireConfig.STOP_MAX_AIM_ERROR_DEG)) return "aim off";
        return null;
    }

    /** How far a locked turret points from the target now. TurretAutoAlign's own delta stops updating in STOP mode. */
    static double aimErrorDeg(Position pose, Point target, double turretDeg) {
        double offsetDeg = TurretConfig.TURRET_OFFSET_DEG + TurretAutoAlign.bearingTurretOffsetDeg(target, pose.toPoint());
        double aimDeg = Math.toDegrees(TurretAutoAlign.calculateTargetAngleRad(target, pose, offsetDeg));
        return MathFunctions.angleWrapDeg(aimDeg - turretDeg);
    }
}
