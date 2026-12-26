package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path;

import java.util.ArrayList;
import java.util.List;

/**
 * The shape of one part of a path. A curve only says where it is. {@link Path} works out its
 * length, direction and curvature, so any lambda is a valid curve.
 */
@FunctionalInterface
public interface Curve {
    /** The point at t, from 0 at the start to 1 at the end. t does not need to follow distance. */
    Vector2d at(double t);

    static Curve line(Vector2d start, Vector2d end) {
        return bezier(start, end);
    }

    /** A Bezier curve of any degree. It touches the first and last points and is pulled toward the others. */
    static Curve bezier(Vector2d... controlPoints) {
        Vector2d[] control = controlPoints.clone();
        return t -> {
            Vector2d[] p = control.clone();
            for (int left = p.length - 1; left > 0; left--) {
                for (int i = 0; i < left; i++) p[i] = p[i].times(1 - t).plus(p[i + 1].times(t));
            }
            return p[0];
        };
    }

    /**
     * A smooth curve through every point, leaving the first one in startDirection (radians). It is
     * a centripetal Catmull-Rom spline, which does not loop or overshoot between uneven points.
     */
    static Curve spline(double startDirection, Vector2d... points) {
        List<Vector2d> p = new ArrayList<>();
        for (Vector2d point : points) {
            if (p.isEmpty() || !(point.distanceTo(p.get(p.size() - 1)) <= 1e-6)) p.add(point);
        }
        int spans = p.size() - 1;
        if (spans == 0) return t -> points[0];

        Vector2d leaving = new Vector2d(Math.cos(startDirection), Math.sin(startDirection));
        Curve[] beziers = new Curve[spans];
        for (int i = 0; i < spans; i++) {
            Vector2d a = p.get(i);
            Vector2d b = p.get(i + 1);
            Vector2d leaveA = i == 0
                    ? a.plus(leaving.times(a.distanceTo(b) / 3))
                    : handle(p.get(i - 1), a, b);
            Vector2d reachB = i == spans - 1
                    ? b.plus(a.minus(b).times(1.0 / 3))
                    : handle(p.get(i + 2), b, a);
            beziers[i] = bezier(a, leaveA, reachB, b);
        }
        return t -> {
            int i = Math.min(spans - 1, (int) (t * spans));
            return beziers[i].at(t * spans - i);
        };
    }

    /** The Bezier control point next to b that makes b to c continue smoothly from a to b. */
    static Vector2d handle(Vector2d a, Vector2d b, Vector2d c) {
        double ab = a.distanceTo(b);
        double bc = b.distanceTo(c);
        double both = Math.sqrt(ab * bc);
        return c.times(ab).minus(a.times(bc)).plus(b.times(2 * ab + 3 * both + bc)).times(1 / (3 * (ab + both)));
    }
}
