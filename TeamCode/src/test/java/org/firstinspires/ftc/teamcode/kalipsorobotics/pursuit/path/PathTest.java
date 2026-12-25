package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

public class PathTest {
    private static final Heading HOLD = Heading.hold();
    private static final Path ORIGIN = Path.from(new Pose2d(0, 0, 0));

    private static Vector2d v(double x, double y) {
        return new Vector2d(x, y);
    }

    private static Pose2d deg(double x, double y, double heading) {
        return Pose2d.degrees(x, y, heading);
    }

    private static List<Pose2d> poses(Path path) {
        List<Pose2d> all = new ArrayList<>();
        for (Path.Segment segment : path.segments()) all.addAll(segment.poses);
        return all;
    }

    private static double length(Path path) {
        double length = 0;
        List<Pose2d> poses = poses(path);
        for (int i = 1; i < poses.size(); i++) length += poses.get(i - 1).distanceTo(poses.get(i));
        return length;
    }

    private static double closest(Path path, double x, double y) {
        double closest = Double.MAX_VALUE;
        for (Pose2d pose : poses(path)) closest = Math.min(closest, pose.position().distanceTo(v(x, y)));
        return closest;
    }

    /** Direction the robot leaves a segment's first pose in. */
    private static double leaves(Path path, int segment) {
        List<Pose2d> poses = path.segments().get(segment).poses;
        return poses.get(1).position().minus(poses.get(0).position()).angle();
    }

    private static int stops(Path path) {
        int stops = 0;
        for (Path.Segment segment : path.segments()) if (segment.fromRest) stops++;
        return stops - 1;
    }

    private static void assertPose(Pose2d expected, Pose2d actual) {
        assertEquals(expected.x, actual.x, 1e-9);
        assertEquals(expected.y, actual.y, 1e-9);
        assertEquals(0, Heading.turn(expected.heading, actual.heading), 1e-9);
    }

    private static void assertEvenlySpaced(Path path, double tolerance) {
        for (Path.Segment segment : path.segments()) {
            List<Pose2d> p = segment.poses;
            double first = p.get(0).distanceTo(p.get(1));
            for (int i = 1; i < p.size(); i++) {
                double gap = p.get(i - 1).distanceTo(p.get(i));
                assertTrue("gap " + gap, gap <= 1 + tolerance);
                assertEquals(first, gap, tolerance);
            }
        }
    }

    // Sampling

    @Test
    public void quarterCircleLambdaHasTheRightLengthAndEvenSamples() {
        Curve quarter = t -> v(30 * Math.sin(t * Math.PI / 2), 30 - 30 * Math.cos(t * Math.PI / 2));
        Path path = ORIGIN.then(quarter, Heading.tangent());
        assertEquals(30 * Math.PI / 2, length(path), 0.01 * 30 * Math.PI / 2);
        assertEvenlySpaced(path, 0.02);
        assertPose(new Pose2d(30, 30, path.end().heading), path.end());
        assertEquals(Math.PI / 2, path.end().heading, 2e-3);
    }

    @Test
    public void unevenParameterSpeedIsStillSampledEvenly() {
        for (int power : new int[]{2, 4, 10, 40}) {
            assertEvenlySpaced(ORIGIN.then(t -> v(100 * Math.pow(t, power), 0), HOLD), 0.05);
            assertEvenlySpaced(ORIGIN.then(t -> v(100 - 100 * Math.pow(1 - t, power), 0), HOLD), 0.05);
            assertEvenlySpaced(ORIGIN.then(t -> v(30 * Math.sin(Math.pow(t, power)),
                    30 - 30 * Math.cos(Math.pow(t, power))), HOLD), 0.05);
        }
    }

    @Test
    public void aCurveThatEasesInAndOutKnowsItsDirectionAtTheEnds() {
        Path up = Path.from(new Pose2d(24, 24, -2)).lineTo(HOLD, v(24, 48));
        for (int power : new int[]{1, 2, 4, 6, 20}) {
            Path eased = up.then(t -> v(24 + 30 * Math.pow(t, power), 48 + 40 * Math.pow(t, power)), Heading.tangent());
            assertFalse("power " + power, eased.segments().get(1).fromRest);
            assertEquals(Math.atan2(40, 30), eased.end().heading, 1e-6);
            assertPose(new Pose2d(24, 48, -2), eased.segments().get(1).poses.get(0));
            assertEquals(-2, eased.segments().get(1).poses.get(1).heading, 0.3);
            Path alreadyFacing = Path.from(new Pose2d(24, 24, Math.PI))
                    .then(t -> v(24 - 40 * Math.pow(t, power), 24), Heading.tangent());
            for (Pose2d pose : poses(alreadyFacing)) assertEquals(0, Heading.turn(Math.PI, pose.heading), 1e-6);
            Path easedOut = Path.from(new Pose2d(24, 24, Math.PI))
                    .then(t -> v(-16 + 40 * Math.pow(1 - t, power), 24), HOLD).lineTo(HOLD, v(24, 24));
            assertTrue("power " + power, easedOut.segments().get(1).fromRest);
        }
    }

    @Test
    public void aLambdaThatWaitsBeforeItMovesStartsInTheRightDirection() {
        Path path = Path.from(new Pose2d(5, 5, 0))
                .then(t -> v(5, 5 + 40 * Math.max(0, t - 0.37)), Heading.tangent().plus(-Math.PI / 2));
        for (Pose2d pose : poses(path)) assertEquals(0, pose.heading, 1e-6);
    }

    // Joining parts

    @Test
    public void segmentIndexCountsCalls() {
        Path path = ORIGIN.waypoints(6, deg(30, 0, 0), deg(30, 30, 0), deg(60, 30, 0))
                .lineTo(HOLD, v(90, 30)).turnTo(1).splineTo(HOLD, v(90, 60), v(60, 60));
        int last = 0;
        for (Path.Segment segment : path.segments()) {
            assertTrue(segment.index == last || segment.index == last + 1);
            last = segment.index;
        }
        assertEquals(3, last);
        assertTrue(path.segments().size() > 4);
        assertEquals(0, path.segments().get(4).index);
        assertEquals(1, path.segments().get(5).index);
    }

    @Test
    public void onlyTurnsInPlaceAndReversalsStartFromRest() {
        Path path = ORIGIN.lineTo(HOLD, v(20, 0))
                .lineTo(HOLD, v(20, 20))
                .turnTo(1)
                .lineTo(HOLD, v(20, 40))
                .lineTo(HOLD, v(20, 10))
                .lineTo(HOLD, v(40, -10));
        boolean[] expected = {true, false, true, true, true, false};
        for (int i = 0; i < expected.length; i++) {
            assertEquals("segment " + i, expected[i], path.segments().get(i).fromRest);
        }
    }

    @Test
    public void aSquareCornerIsDrivenThroughWhateverTheHeadingOrCurve() {
        for (int degrees = 0; degrees < 360; degrees += 7) {
            double a = Math.toRadians(degrees);
            Vector2d out = v(20 * Math.cos(a), 20 * Math.sin(a));
            Vector2d side = v(-out.y, out.x);
            Path bend = ORIGIN.bezierTo(HOLD, out, out.plus(side));
            assertFalse(ORIGIN.lineTo(HOLD, out).lineTo(HOLD, out.plus(side)).segments().get(1).fromRest);
            assertFalse(bend.lineTo(HOLD, side).segments().get(1).fromRest);
            assertFalse(bend.lineTo(HOLD, out.times(2).plus(side)).segments().get(1).fromRest);
        }
    }

    @Test
    public void branchesFromOnePrefixAreIndependent() {
        Path prefix = ORIGIN.lineTo(HOLD, v(20, 0));
        Path left = prefix.lineTo(HOLD, v(40, 20)).turnTo(1);
        Path right = prefix.lineTo(HOLD, v(40, -20));
        assertEquals(1, prefix.segments().size());
        assertPose(new Pose2d(20, 0, 0), prefix.end());
        assertPose(new Pose2d(40, 20, 1), left.end());
        assertPose(new Pose2d(40, -20, 0), right.end());
        assertEquals(1, right.segments().get(1).index);
    }

    @Test(expected = UnsupportedOperationException.class)
    public void segmentsCannotBeChanged() {
        ORIGIN.lineTo(HOLD, v(20, 0)).segments().clear();
    }

    @Test(expected = UnsupportedOperationException.class)
    public void posesCannotBeChanged() {
        ORIGIN.lineTo(HOLD, v(20, 0)).segments().get(0).poses.clear();
    }

    @Test(expected = IllegalArgumentException.class)
    public void aCurveThatStartsElsewhereIsRejected() {
        ORIGIN.then(Curve.line(v(0, 0.05), v(20, 0)), HOLD);
    }

    @Test
    public void aCurveThatStartsWithinAMillimeterIsAccepted() {
        assertPose(new Pose2d(20, 0, 0), ORIGIN.then(Curve.line(v(0, 0.03), v(20, 0)), HOLD).end());
    }

    // splineTo and bezierTo

    @Test
    public void splineToKeepsThePathsDirection() {
        Path path = ORIGIN.lineTo(HOLD, v(20, 0)).splineTo(Heading.tangent(), v(35, 15), v(20, 40));
        assertFalse(path.segments().get(1).fromRest);
        assertEquals(0, leaves(path, 1), 0.06);
        assertEquals(0, path.segments().get(1).poses.get(1).heading, 0.12);
        assertEquals(0, closest(path, 35, 15), 0.51);
        assertPose(new Pose2d(20, 40, path.end().heading), path.end());
    }

    @Test
    public void splineToHeadsForItsFirstPointWhenTheRobotIsAtRest() {
        double toFirst = Math.atan2(20, 10);
        Path[] starts = {ORIGIN, ORIGIN.turnTo(-2), ORIGIN.lineTo(HOLD, v(-10, -20)).lineTo(HOLD, v(0, 0)).turnTo(1)};
        for (Path start : starts) {
            Path path = start.splineTo(HOLD, v(10, 20), v(40, 20));
            assertEquals(toFirst, leaves(path, path.segments().size() - 1), 0.05);
        }
    }

    @Test
    public void splineToThatTurnsBackStopsFirst() {
        Path path = ORIGIN.lineTo(HOLD, v(20, 0)).splineTo(HOLD, v(5, 10), v(0, 30));
        assertTrue(path.segments().get(1).fromRest);
        assertEquals(Math.atan2(10, -15), leaves(path, 1), 0.05);
    }

    @Test
    public void splineToIgnoresAFirstPointThatRepeatsTheEnd() {
        Path plain = ORIGIN.splineTo(HOLD, v(0, 20), v(20, 40));
        Path repeated = ORIGIN.splineTo(HOLD, v(0, 0), v(0, 20), v(20, 40));
        assertEquals(Math.PI / 2, leaves(plain, 0), 0.05);
        assertEquals(leaves(plain, 0), leaves(repeated, 0), 1e-6);

        Path left = ORIGIN.lineTo(HOLD, v(-20, 0));
        assertFalse(left.splineTo(HOLD, v(-20, 0), v(-40, 10)).segments().get(1).fromRest);
        assertEquals(length(left.splineTo(HOLD, v(-40, 10))),
                length(left.splineTo(HOLD, v(-20, 0), v(-40, 10))), 1e-6);
    }

    @Test
    public void bezierToWorksFirstAfterATurnAndAfterAReversal() {
        Vector2d[] control = {v(0, 20), v(20, 20)};
        Path first = ORIGIN.bezierTo(HOLD, control);
        Path afterTurn = ORIGIN.turnTo(2).bezierTo(HOLD, control);
        Path reversing = ORIGIN.lineTo(HOLD, v(0, -20)).lineTo(HOLD, v(0, 0)).lineTo(HOLD, v(0, -5))
                .bezierTo(HOLD, control);
        for (Path path : new Path[]{first, afterTurn, reversing}) {
            Path.Segment last = path.segments().get(path.segments().size() - 1);
            assertTrue(last.fromRest);
            assertEquals(20, path.end().x, 0);
            assertEquals(20, path.end().y, 0);
            assertEquals(Math.PI / 2, leaves(path, path.segments().size() - 1), 0.06);
        }
    }

    // waypoints

    @Test
    public void cornersAreRoundedAndTheEndIsExact() {
        Path path = ORIGIN.waypoints(6, deg(40, 0, 0), deg(40, 40, 90));
        // A quadratic corner passes cut * sqrt(2) / 4 from the corner itself.
        assertEquals(6 * Math.sqrt(2) / 4, closest(path, 40, 0), 0.1);
        assertPose(new Pose2d(0, 0, 0), poses(path).get(0));
        assertPose(deg(40, 40, 90), path.end());
        assertEquals(0, stops(path));
        assertEvenlySpaced(ORIGIN.waypoints(0, deg(40, 0, 0)), 1e-9);
    }

    @Test
    public void waypointHeadingsTurnEvenlyAndReachEachCornersHeadingBesideIt() {
        Path path = ORIGIN.waypoints(6, deg(40, 0, 80), deg(40, 40, -20));
        for (Pose2d pose : poses(path)) {
            if (pose.y == 0) assertEquals(80 * pose.x / 40, Math.toDegrees(pose.heading), 1e-6);
            if (pose.x == 40) assertEquals(80 - 100 * pose.y / 40, Math.toDegrees(pose.heading), 1e-6);
        }
    }

    @Test
    public void aHalfTurnBetweenWaypointsGoesTheWayTheSignSays() {
        for (int from = -180; from <= 180; from++) {
            Path path = Path.from(deg(0, 0, from)).waypoints(6, deg(40, 0, from - 180), deg(40, 40, from));
            for (Pose2d pose : path.segments().get(0).poses) {
                assertEquals("from " + from, from - 180 * pose.x / 40, Math.toDegrees(pose.heading), 1e-6);
            }
            assertEquals("from " + from, Math.toRadians(from - 90),
                    path.segments().get(2).poses.get(14).heading, Math.toRadians(5));
        }
    }

    @Test
    public void noCornerCutGoesThroughEveryPoint() {
        Path path = ORIGIN.waypoints(0, deg(20, 0, 0), deg(30, 20, 0), deg(50, 20, 0));
        assertEquals(3, path.segments().size());
        assertEquals(0, closest(path, 20, 0), 1e-9);
        assertEquals(0, closest(path, 30, 20), 1e-9);
    }

    @Test
    public void waypointsReverseAtTheExactPoint() {
        Path path = ORIGIN.waypoints(6, deg(40, 0, 0), deg(5, 10, 0));
        assertEquals(1, stops(path));
        assertEquals(0, closest(path, 40, 0), 1e-9);
        assertPose(deg(5, 10, 0), path.end());
    }

    @Test
    public void aRepeatedWaypointTurnsInPlace() {
        Path path = ORIGIN.waypoints(6, deg(40, 0, 0), deg(40, 0, 90), deg(40, 40, 90));
        assertEquals(3, path.segments().size());
        assertEquals(1, path.segments().get(1).poses.size());
        assertPose(deg(40, 0, 90), path.segments().get(1).poses.get(0));
        assertEquals(2, stops(path));
    }

    @Test
    public void aFirstWaypointAtTheStartIsHarmless() {
        Path path = ORIGIN.waypoints(6, deg(0, 0, 0), deg(40, 0, 0), deg(40, 40, 0));
        assertPose(deg(40, 40, 0), path.end());
        assertEquals(length(ORIGIN.waypoints(6, deg(40, 0, 0), deg(40, 40, 0))), length(path), 1e-9);
    }

    @Test
    public void cutsThatMeetShareTheLegBetweenThem() {
        Path path = ORIGIN.waypoints(20, deg(40, 0, 0), deg(40, 10, 90), deg(80, 10, 90));
        assertEquals(0, closest(path, 40, 5), 1e-9);
        assertEquals(0, stops(path));
        assertPose(deg(80, 10, 90), path.end());
        List<Pose2d> all = poses(path);
        for (int i = 1; i < all.size(); i++) assertTrue(all.get(i - 1).distanceTo(all.get(i)) <= 1.01);
    }

    @Test
    public void callsCanBeMixed() {
        Path curve = ORIGIN.bezierTo(Heading.tangent(), v(20, 0), v(20, 20));
        Path path = curve.waypoints(6, deg(20, 50, 90), deg(50, 50, 0))
                .splineTo(HOLD, v(70, 60), v(90, 50))
                .waypoints(6, deg(100, 30, 45))
                .bezierTo(Heading.facing(0, 0), v(105, 10), v(80, 0));
        assertEquals(0, stops(path));
        assertEquals(0, closest(path, 20, 20), 1e-9);
        assertEquals(0, closest(path, 90, 50), 1e-9);
        assertEquals(0, closest(path, 100, 30), 1e-9);
        assertPose(new Pose2d(80, 0, -Math.PI), path.end());
    }

    // Odd input

    @Test
    public void anEmptyPathStaysAtItsStart() {
        Path path = Path.from(new Pose2d(3, 4, 5));
        assertTrue(path.segments().isEmpty());
        assertPose(path.start(), path.end());
        assertPose(path.start(), path.waypoints(6).end());
    }

    @Test
    public void aPartWithNoLengthOnlyTurns() {
        Path[] paths = {ORIGIN.lineTo(Heading.linearTo(1), v(0, 0)), ORIGIN.bezierTo(Heading.linearTo(1), v(0, 0), v(0, 0)),
                ORIGIN.splineTo(Heading.linearTo(1), v(0, 0)), ORIGIN.turnTo(1)};
        for (Path path : paths) {
            assertEquals(1, poses(path).size());
            assertPose(new Pose2d(0, 0, 1), path.end());
        }
    }

    @Test
    public void aLoopBackToItsStartIsNotATurnInPlace() {
        Path path = ORIGIN.then(t -> v(10 * Math.sin(2 * Math.PI * t), 10 - 10 * Math.cos(2 * Math.PI * t)), HOLD);
        assertEquals(20 * Math.PI, length(path), 0.2);
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanBezierPointIsRejected() {
        ORIGIN.bezierTo(HOLD, v(10, Double.NaN), v(20, 20));
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanSplinePointIsRejected() {
        ORIGIN.splineTo(HOLD, v(10, 0), v(Double.NaN, 5), v(20, 20));
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanWaypointIsRejected() {
        ORIGIN.waypoints(6, deg(10, 0, 0), deg(20, Double.NaN, 0), deg(30, 0, 0));
    }

    @Test(expected = IllegalArgumentException.class)
    public void nanHeadingIsRejected() {
        ORIGIN.waypoints(6, deg(10, 0, 0), deg(20, 0, Double.NaN));
    }

    @Test(expected = IllegalArgumentException.class)
    public void aLambdaThatBreaksPartwayIsRejected() {
        ORIGIN.then(t -> v(20 * t, Math.sqrt(0.5 - t) - Math.sqrt(0.5)), HOLD);
    }
}
