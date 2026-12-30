package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.CollisionAvoidConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.RobotFootprint;
import java.util.Arrays;

/** Prints zones.json for zones.mjs by asking the real CollisionAvoid. Not robot code. */
public class ZoneDump {
    static String robot(String name, double x, double y, double deg, double vy) {
        Position p = new Position(x, y, Math.toRadians(deg));
        double ahead = vy * CollisionAvoidConfig.LOOKAHEAD_MS;
        return "\"" + name + "\":{\"x\":" + x + ",\"y\":" + y + ",\"aheadMm\":" + ahead
                + ",\"now\":" + CollisionAvoid.xErrorMm(p, 0) + ",\"error\":" + CollisionAvoid.xErrorMm(p, vy)
                + ",\"power\":" + new CollisionAvoid().xPower(p, vy)
                + ",\"corners\":" + Arrays.deepToString(RobotFootprint.corners(p.toPoint(), p.getTheta())) + "}";
    }

    public static void main(String[] a) {
        double f = FieldConfig.FIELD_MM, c = f / 2;
        StringBuilder s = new StringBuilder("{\"kp\":" + CollisionAvoidConfig.KP + ",\"field\":" + f + ",\"radius\":" + CollisionAvoidConfig.ZONE_RADIUS_MM
                + ",\"offX\":" + CollisionAvoidConfig.ZONE_OFFSET_X_MM + ",\"offY\":" + CollisionAvoidConfig.ZONE_OFFSET_Y_MM
                + ",\"robotWidth\":" + RobotFootprint.WIDTH_MM + ",\"lookaheadMs\":" + CollisionAvoidConfig.LOOKAHEAD_MS
                + ",\"legs\":" + Arrays.deepToString(new double[][]{FieldConfig.HIVE_LEG_LOW_X, FieldConfig.HIVE_LEG_HIGH_X}) + ",\"flowers\":[");
        Point[] fl = {FieldConfig.FLOWER_1_POINT, FieldConfig.FLOWER_2_POINT};
        for (int i = 0; i < 2; i++) s.append(i > 0 ? "," : "").append("[" + fl[i].getX() + "," + fl[i].getY() + "]");
        s.append("],\"robots\":{")
                .append(robot("between", c, c, 90, 0)).append(",")
                .append(robot("touching", c + 620, c - 640, 65, 0)).append(",")
                .append(robot("ahead", c - 400, c + 960, -90, -1)).append(",")
                .append(robot("math", c - 170, c - 330, 60, 0)).append("},\"rows\":[");
        // Shrink the robot to a 1 mm dot and scan: every place that gets a push is a zone.
        RobotFootprint.WIDTH_MM = 1; RobotFootprint.FRONT_MM = 0.5; RobotFootprint.BACK_MM = 0.5;
        boolean first = true;
        for (double y = 0.5; y < f; y += 10) {
            double from = -1;
            for (double x = 0; x <= f; x += 4) {
                boolean in = CollisionAvoid.xErrorMm(new Position(x, y, 0), 0) != 0;
                if (in && from < 0) from = x;
                if (!in && from >= 0) {
                    s.append(first ? "" : ",").append("[" + y + "," + from + "," + (x - 4) + "]");
                    first = false; from = -1;
                }
            }
        }
        System.out.println(s.append("]}"));
    }
}
