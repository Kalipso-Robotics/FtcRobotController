package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain;

import org.firstinspires.ftc.teamcode.kalipsorobotics.PID.PidNav;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.CollisionAvoidConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Segment;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.RobotFootprint;

/**
 * Keeps the robot off the Hive feet in TeleOp: when a side of the robot crosses one of the half circle zones, now or
 * soon at the current Y velocity, a PID pushes the robot along field X, away from that zone. Y and turn stay manual.
 * Zones and gains are in CollisionAvoidConfig.
 */
public class CollisionAvoid {
    private final PidNav pid = new PidNav(0, 0, 0);

    /** Drive power to add along field +x. 0 when clear. Call every loop while driving. */
    public double xPower(Position robot, double vyMmPerMs) {
        pid.setP(CollisionAvoidConfig.KP);
        pid.setI(CollisionAvoidConfig.KI);
        pid.setD(CollisionAvoidConfig.KD);
        double error = xErrorMm(robot, vyMmPerMs);
        double power = pid.getPower(error); // also when clear, so the next derivative starts from 0
        if (error == 0) {
            pid.setErrorIntegral(0);
            return 0;
        }
        return MathFunctions.clamp(power, -CollisionAvoidConfig.MAX_POWER, CollisionAvoidConfig.MAX_POWER);
    }

    /** How far to move along field x to clear the zones (signed). */
    static double xErrorMm(Position robot, double vyMmPerMs) {
        double center = FieldConfig.FIELD_MM / 2;
        int steps = Math.max(1, CollisionAvoidConfig.LOOKAHEAD_STEPS);
        double error = 0;
        for (int xSide = -1; xSide <= 1; xSide += 2) {
            double zoneX = center + xSide * CollisionAvoidConfig.ZONE_OFFSET_X_MM;
            // The shorter way out: outward or inward, split at the middle of the zone. xSide points outward.
            double pushSign = robot.getX() < zoneX - xSide * CollisionAvoidConfig.ZONE_RADIUS_MM / 2 ? -1 : 1;
            double overlap = 0;
            for (int ySide = -1; ySide <= 1; ySide += 2) {
                Position zone = new Position(zoneX, center + ySide * CollisionAvoidConfig.ZONE_OFFSET_Y_MM, 0);
                for (int i = 0; i <= steps; i++) {
                    double y = robot.getY() + vyMmPerMs * CollisionAvoidConfig.LOOKAHEAD_MS * i / steps;
                    double[][] body = RobotFootprint.corners(new Point(robot.getX(), y), robot.getTheta());
                    overlap = Math.max(overlap, overlapMm(body, zone, -xSide, pushSign));
                }
            }
            error += pushSign * overlap;
        }
        return error;
    }

    /**
     * How far the body must move along pushSign * x to leave the half circle. 0 = no side of the body crosses it.
     *
     * @param bulgeSign 1 = the half circle bulges toward +x from its flat side, -1 = toward -x
     */
    private static double overlapMm(double[][] body, Position zone, double bulgeSign, double pushSign) {
        double radius = CollisionAvoidConfig.ZONE_RADIUS_MM;
        double[][] inHalf = RobotFootprint.clip(body, 0, zone.getX(), bulgeSign > 0);
        double overlap = 0;
        for (int i = 0; i < inHalf.length; i++) {
            double[] a = inHalf[i];
            double[] b = inHalf[(i + 1) % inHalf.length];
            Position start = new Position(a[0], a[1], 0);
            Position finish = new Position(b[0], b[1], 0);
            Position exit = lastPointInside(start, finish, zone, radius);
            Position entry = lastPointInside(finish, start, zone, radius);
            if (exit == null || entry == null) {
                continue;
            }
            // ponytail: ends and middle only, up to a few mm short on a slanted side; sample more points if that matters
            for (double t = 0; t <= 1; t += 0.5) {
                double x = entry.getX() + t * (exit.getX() - entry.getX());
                double dy = entry.getY() + t * (exit.getY() - entry.getY()) - zone.getY();
                // Pushed inward it leaves through the arc, pushed outward through the flat side
                double toEdge = pushSign == bulgeSign ? Math.sqrt(Math.max(0, radius * radius - dy * dy)) : 0;
                overlap = Math.max(overlap, toEdge - pushSign * (x - zone.getX()));
            }
        }
        return overlap;
    }

    /** Going from start to finish, the last point in the circle: where the side leaves it, or finish if it ends inside. Null = misses it. */
    private static Position lastPointInside(Position start, Position finish, Position circle, double radius) {
        return new Segment(start, finish).lineCircleIntersection(circle, radius)
                .orElse(finish.distanceTo(circle) <= radius ? finish : null);
    }
}
