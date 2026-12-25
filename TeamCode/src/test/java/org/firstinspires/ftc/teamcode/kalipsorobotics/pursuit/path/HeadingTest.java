package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.List;

public class HeadingTest {
    private static final Vector2d[] BEND = {new Vector2d(30, 0), new Vector2d(30, 30)};

    private static List<Pose2d> only(Path path) {
        assertEquals(1, path.segments().size());
        return path.segments().get(0).poses;
    }

    private static Path at(double degrees) {
        return Path.from(Pose2d.degrees(0, 0, degrees));
    }

    private static void assertSameAngle(double expected, double actual, double tolerance) {
        assertEquals(0, Heading.turn(expected, actual), tolerance);
    }

    /** Fails if the heading changes faster than radiansPerInch anywhere, joins included. */
    private static void assertNoStep(Path path, double radiansPerInch) {
        Pose2d last = path.start();
        for (Path.Segment segment : path.segments()) {
            for (Pose2d pose : segment.poses) {
                double step = Math.abs(Heading.turn(last.heading, pose.heading));
                assertTrue("step of " + step + " at " + pose, step <= radiansPerInch * last.distanceTo(pose) + 1e-6);
                last = pose;
            }
        }
    }

    @Test
    public void holdKeepsTheStartHeading() {
        for (Pose2d pose : only(at(37).bezierTo(Heading.hold(), BEND))) {
            assertEquals(Math.toRadians(37), pose.heading, 1e-12);
        }
    }

    @Test
    public void linearToTurnsEvenlyByDistance() {
        List<Pose2d> poses = only(at(10).lineTo(Heading.linearTo(Math.toRadians(100)), new Vector2d(30, 0)));
        for (Pose2d pose : poses) assertEquals(Math.toRadians(10 + 3 * pose.x), pose.heading, 1e-9);
        assertEquals(30, poses.get(poses.size() - 1).x, 0);
    }

    @Test
    public void linearToCrossesTheSeamTheShortWay() {
        Path left = at(170).lineTo(Heading.linearTo(Math.toRadians(-170)), new Vector2d(20, 0));
        Path right = at(-170).lineTo(Heading.linearTo(Math.toRadians(170)), new Vector2d(20, 0));
        assertNoStep(left, Math.toRadians(1.001));
        assertNoStep(right, Math.toRadians(1.001));
        assertSameAngle(Math.toRadians(-170), left.end().heading, 1e-9);
        assertSameAngle(Math.toRadians(170), right.end().heading, 1e-9);
    }

    @Test
    public void halfTurnGoesTheWayTheSignSays() {
        Vector2d end = new Vector2d(20, 0);
        for (int from = -180; from <= 180; from++) {
            Pose2d left = only(at(from).lineTo(Heading.linearTo(Math.toRadians(from + 180)), end)).get(10);
            Pose2d right = only(at(from).lineTo(Heading.linearTo(Math.toRadians(from - 180)), end)).get(10);
            assertEquals("left from " + from, Math.toRadians(from + 90), left.heading, 1e-8);
            assertEquals("right from " + from, Math.toRadians(from - 90), right.heading, 1e-8);
        }
    }

    @Test
    public void tangentFacesTheDirectionOfTravel() {
        Curve circle = t -> new Vector2d(20 * Math.sin(1.5 * Math.PI * t), 20 - 20 * Math.cos(1.5 * Math.PI * t));
        List<Pose2d> poses = only(at(0).then(circle, Heading.tangent()));
        for (int i = 0; i < poses.size(); i++) {
            assertSameAngle(1.5 * Math.PI * i / (poses.size() - 1), poses.get(i).heading, 2e-3);
        }
    }

    @Test
    public void tangentPlusPiDrivesBackward() {
        Path path = at(180).bezierTo(Heading.tangent().plus(Math.PI), BEND);
        assertSameAngle(Math.PI, path.segments().get(0).poses.get(1).heading, 0.1);
        assertSameAngle(-Math.PI / 2, path.end().heading, 2e-3);
        assertNoStep(path, 0.2);
    }

    @Test
    public void facingLooksAtThePointOnceTheBlendIsOver() {
        List<Pose2d> poses = only(at(90).lineTo(Heading.facing(20, 30), new Vector2d(40, 0)));
        for (Pose2d pose : poses) {
            if (pose.x >= 12) assertSameAngle(Math.atan2(30, 20 - pose.x), pose.heading, 1e-9);
        }
        assertEquals(Math.PI / 2, poses.get(0).heading, 1e-9);
    }

    @Test
    public void facingAcrossTheSeamDoesNotStep() {
        // The point is to the left of a robot that drives past it, so its angle crosses 180 degrees.
        Path path = Path.from(new Pose2d(0, 20, Math.PI)).lineTo(Heading.facing(-30, 0), new Vector2d(0, -20));
        assertNoStep(path, 0.12);
    }

    @Test
    public void plusTurnsAnyRule() {
        Path path = at(0).lineTo(Heading.linearTo(1).plus(0.5), new Vector2d(40, 0));
        assertEquals(0, path.segments().get(0).poses.get(0).heading, 1e-9);
        assertEquals(1.5, path.end().heading, 1e-9);
    }

    @Test
    public void aJumpBetweenRulesIsBlendedOverTheFirstFoot() {
        List<Pose2d> poses = only(at(90).lineTo(Heading.tangent(), new Vector2d(36, 0)));
        for (Pose2d pose : poses) {
            assertEquals(Math.PI / 2 * Math.max(0, 1 - pose.x / 12), pose.heading, 1e-9);
        }
    }

    @Test
    public void aJumpOnAShortPartIsBlendedOverAllOfIt() {
        for (double length : new double[]{0.3, 1, 4.5, 11.9}) {
            Path path = at(-120).lineTo(Heading.tangent(), new Vector2d(length, 0))
                    .lineTo(Heading.hold(), new Vector2d(length + 20, 0));
            assertNoStep(path, Math.toRadians(120) / length * 1.001);
            assertSameAngle(0, path.end().heading, 1e-9);
        }
    }

    @Test
    public void everyPairOfRulesJoinsWithoutAStep() {
        Heading[] rules = {Heading.hold(), Heading.linearTo(3), Heading.linearTo(-3), Heading.tangent(),
                Heading.tangent().plus(Math.PI), Heading.facing(60, -90), Heading.linearTo(1).plus(-2)};
        for (Heading first : rules) {
            for (Heading second : rules) {
                Path path = at(150).bezierTo(first, BEND)
                        .bezierTo(second, new Vector2d(30, 60), new Vector2d(0, 60))
                        .lineTo(first, new Vector2d(-40, 60));
                assertNoStep(path, 0.6);
            }
        }
    }
}
