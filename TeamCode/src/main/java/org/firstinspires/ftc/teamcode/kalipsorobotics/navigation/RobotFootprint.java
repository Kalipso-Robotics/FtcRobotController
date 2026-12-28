package org.firstinspires.ftc.teamcode.kalipsorobotics.navigation;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;

/**
 * The robot's body as a rectangle on the floor, for checking whether it would touch an obstacle.
 * The robot center is the origin and the body's +x is the direction its FRONT faces. Both ends have
 * an intake (front and back), and both share one pool of at most 4 balls.
 * All units are mm in the FieldConfig frame.
 *
 * Numbers from the team's measurement of the robot (the intake grab points keep the old 40 mm gap to the tips; PLACEHOLDER).
 */
public class RobotFootprint {
    /** Full width, side to side. */
    public static double WIDTH_MM = 337;
    /** Center to the front tip, including the intake. */
    public static double FRONT_MM = 252;
    /** Center to the back. */
    public static double BACK_MM = 252;
    /** Front intake: center to where the ball sits when it is held. Must be at most FRONT_MM. */
    public static double FRONT_GRAB_MM = 212;
    /** Back intake: center to where the ball sits when it is held. Must be at most BACK_MM. PLACEHOLDER. */
    public static double BACK_GRAB_MM = 212;
    /** A ball is 71 mm across (game manual). */
    public static final double BALL_RADIUS_MM = 35.5;

    /** Center to the held ball for the front intake (back = false) or the back intake (back = true). */
    public static double grabMm(boolean back) {
        return back ? BACK_GRAB_MM : FRONT_GRAB_MM;
    }

    /**
     * Center to the ball center when the leading tip just touches the ball. The intake can then pull
     * the ball in, so the ball may sit right against a Hive leg.
     */
    public static double pullInMm(boolean back) {
        return (back ? BACK_MM : FRONT_MM) + BALL_RADIUS_MM;
    }

    /** The four body corners for a robot centered at c facing headingRad, as {x, y} pairs. */
    public static double[][] corners(Point c, double headingRad) {
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);
        double half = WIDTH_MM / 2;
        double[][] local = {{FRONT_MM, half}, {FRONT_MM, -half}, {-BACK_MM, -half}, {-BACK_MM, half}};
        double[][] result = new double[4][2];
        for (int i = 0; i < 4; i++) {
            result[i][0] = c.getX() + local[i][0] * cos - local[i][1] * sin;
            result[i][1] = c.getY() + local[i][0] * sin + local[i][1] * cos;
        }
        return result;
    }

    /**
     * True if the body overlaps the box. Touching edges is not an overlap.
     * Separating axis test: the rectangle and the box only miss each other if some axis (a side
     * direction of either shape) shows a gap between them.
     *
     * @param box      {minX, minY, maxX, maxY}
     * @param marginMM the box is treated as this much bigger on every side
     */
    public static boolean overlaps(Point c, double headingRad, double[] box, double marginMM) {
        double[][] body = corners(c, headingRad);
        double[][] boxCorners = {
                {box[0] - marginMM, box[1] - marginMM}, {box[2] + marginMM, box[1] - marginMM},
                {box[2] + marginMM, box[3] + marginMM}, {box[0] - marginMM, box[3] + marginMM}};

        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);
        double[][] axes = {{1, 0}, {0, 1}, {cos, sin}, {-sin, cos}};
        for (double[] axis : axes) {
            double[] a = project(body, axis);
            double[] b = project(boxCorners, axis);
            if (a[1] <= b[0] || b[1] <= a[0]) {
                return false;
            }
        }
        return true;
    }

    /**
     * Fraction (0..1) of the body's floor area inside the box {minX, minY, maxX, maxY}.
     * Clips the body rectangle to the box (Sutherland-Hodgman) and compares areas (shoelace).
     * Ported from kleongf/FTC_Decode ZoneUtil, but divided by the robot area instead of the union
     * so a long, thin wall strip still reads 1 when the robot is fully in it.
     */
    public static double fractionInside(Point c, double headingRad, double[] box) {
        if (!overlaps(c, headingRad, box, 0)) {
            return 0;
        }
        double[][] poly = corners(c, headingRad);
        // Clip against each box side: x >= minX, y >= minY, x <= maxX, y <= maxY.
        for (int side = 0; side < 4 && poly.length > 0; side++) {
            poly = clip(poly, side % 2, box[side], side < 2);
        }
        return polygonArea(poly) / (WIDTH_MM * (FRONT_MM + BACK_MM));
    }

    /** Keeps the part of the polygon where p[axis] >= limit (keepAbove) or p[axis] <= limit. */
    private static double[][] clip(double[][] poly, int axis, double limit, boolean keepAbove) {
        java.util.List<double[]> out = new java.util.ArrayList<>();
        for (int i = 0; i < poly.length; i++) {
            double[] a = poly[i];
            double[] b = poly[(i + 1) % poly.length];
            boolean aIn = keepAbove ? a[axis] >= limit : a[axis] <= limit;
            boolean bIn = keepAbove ? b[axis] >= limit : b[axis] <= limit;
            if (aIn) {
                out.add(a);
            }
            if (aIn != bIn) {
                double t = (limit - a[axis]) / (b[axis] - a[axis]);
                out.add(new double[]{a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])});
            }
        }
        return out.toArray(new double[0][]);
    }

    private static double polygonArea(double[][] poly) {
        double twice = 0;
        for (int i = 0; i < poly.length; i++) {
            double[] a = poly[i];
            double[] b = poly[(i + 1) % poly.length];
            twice += a[0] * b[1] - b[0] * a[1];
        }
        return Math.abs(twice) / 2;
    }

    /** Smallest and largest position of the points along the axis. */
    private static double[] project(double[][] points, double[] axis) {
        double min = Double.MAX_VALUE;
        double max = -Double.MAX_VALUE;
        for (double[] p : points) {
            double d = p[0] * axis[0] + p[1] * axis[1];
            min = Math.min(min, d);
            max = Math.max(max, d);
        }
        return new double[]{min, max};
    }
}
