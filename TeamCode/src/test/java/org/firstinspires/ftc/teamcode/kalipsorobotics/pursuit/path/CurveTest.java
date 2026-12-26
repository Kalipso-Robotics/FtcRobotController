package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Arrays;

public class CurveTest {
    private static final Vector2d[] POINTS = {
            new Vector2d(3.1, -7.7), new Vector2d(20, 11), new Vector2d(35, -4),
            new Vector2d(50, 9), new Vector2d(41, 30), new Vector2d(12.3, 44.9)};

    private static Vector2d v(double x, double y) {
        return new Vector2d(x, y);
    }

    private static double directionAt(Curve curve, double t) {
        return curve.at(Math.min(1, t + 1e-6)).minus(curve.at(Math.max(0, t - 1e-6))).angle();
    }

    private static void assertSameAngle(double expected, double actual, double tolerance) {
        assertEquals(0, Heading.turn(expected, actual), tolerance);
    }

    @Test
    public void bezierEndsAreExactForEveryDegree() {
        for (int degree : new int[]{1, 2, 3, 5}) {
            Vector2d[] control = Arrays.copyOf(POINTS, degree + 1);
            Curve curve = Curve.bezier(control);
            assertEquals(0, curve.at(0).distanceTo(control[0]), 0);
            assertEquals(0, curve.at(1).distanceTo(control[degree]), 0);
            assertSameAngle(control[1].minus(control[0]).angle(), directionAt(curve, 0), 1e-4);
            assertSameAngle(control[degree].minus(control[degree - 1]).angle(), directionAt(curve, 1), 1e-4);
        }
    }

    @Test
    public void bezierMatchesTheTextbookFormula() {
        Vector2d middle = Curve.bezier(v(0, 0), v(10, 0), v(10, 10)).at(0.25);
        assertEquals(2 * 0.75 * 0.25 * 10 + 0.0625 * 10, middle.x, 1e-12);
        assertEquals(0.0625 * 10, middle.y, 1e-12);
    }

    @Test
    public void bezierIgnoresLaterChangesToItsArray() {
        Vector2d[] control = {v(0, 0), v(10, 0)};
        Curve curve = Curve.bezier(control);
        control[1] = v(99, 99);
        assertEquals(10, curve.at(1).x, 0);
    }

    @Test
    public void splinePassesThroughEveryPoint() {
        Curve curve = Curve.spline(0.4, POINTS);
        for (int i = 0; i < POINTS.length; i++) {
            assertEquals(0, curve.at(i / 5.0).distanceTo(POINTS[i]), 1e-9);
        }
    }

    @Test
    public void splineLeavesInTheAskedDirection() {
        for (double direction = -3; direction <= 3; direction += 0.5) {
            assertSameAngle(direction, directionAt(Curve.spline(direction, POINTS), 0), 1e-3);
            assertSameAngle(direction, directionAt(Curve.spline(direction, v(0, 0), v(20, 0)), 0), 1e-3);
        }
    }

    @Test
    public void splineDirectionDoesNotJumpBetweenSpans() {
        Curve curve = Curve.spline(0.4, POINTS);
        for (int i = 1; i < POINTS.length - 1; i++) {
            double t = i / 5.0;
            double in = curve.at(t).minus(curve.at(t - 1e-6)).angle();
            double out = curve.at(t + 1e-6).minus(curve.at(t)).angle();
            assertSameAngle(in, out, 1e-3);
        }
    }

    @Test
    public void splineDoesNotLoopOrOvershootBetweenUnevenPoints() {
        // A uniform Catmull-Rom spline goes backward in x around the two close points.
        Curve curve = Curve.spline(0, v(0, 0), v(40, 0), v(42, 3), v(80, 3));
        double lastX = 0;
        for (int i = 1; i <= 3000; i++) {
            Vector2d p = curve.at(i / 3000.0);
            assertTrue("turned back at " + p, p.x >= lastX - 1e-9);
            assertTrue("overshot at " + p, p.y > -1.5 && p.y < 4.5);
            lastX = p.x;
        }
    }

    @Test
    public void splineSkipsDuplicatePoints() {
        Curve plain = Curve.spline(0.4, v(0, 0), v(20, 10), v(40, 0));
        Curve repeated = Curve.spline(0.4, v(0, 0), v(0, 0), v(20, 10), v(20, 10), v(40, 0), v(40, 0));
        for (double t = 0; t <= 1; t += 0.05) {
            assertEquals(0, plain.at(t).distanceTo(repeated.at(t)), 1e-9);
        }
    }

    @Test
    public void splineOfOnePointStaysThere() {
        for (Curve curve : new Curve[]{Curve.spline(1, v(5, 6)), Curve.spline(1, v(5, 6), v(5, 6))}) {
            assertEquals(0, curve.at(0).distanceTo(v(5, 6)), 0);
            assertEquals(0, curve.at(1).distanceTo(v(5, 6)), 0);
        }
    }
}
