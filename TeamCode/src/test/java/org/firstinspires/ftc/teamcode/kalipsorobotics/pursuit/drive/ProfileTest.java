package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Heading;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.RandomPath;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Vector2d;

import org.junit.Test;

import java.util.List;
import java.util.Random;

public class ProfileTest {
    private static final Kinematics KINEMATICS = new MecanumKinematics(SimRobot.LEVER_ARM, SimRobot.LEVER_ARM);
    private static final Path ORIGIN = Path.from(new Pose2d(0, 0, 0));

    private final FollowerConfig config = SimRobot.config();

    private List<List<PathPoint>> legs(Path path) {
        return Profile.legs(path, config, new DriveFeedforward(config, KINEMATICS));
    }

    private static Pose2d deg(double x, double y, double heading) {
        return Pose2d.degrees(x, y, heading);
    }

    private double fastest(Path path) {
        double fastest = 0;
        for (PathPoint p : legs(path).get(0)) fastest = Math.max(fastest, p.speed);
        return fastest;
    }

    private void assertWithinLimits(String name, Path path) {
        double distance = 0;
        double wheelLimit = config.speedFraction * (config.nominalVolts - config.kS) / config.kV;
        for (List<PathPoint> leg : legs(path)) {
            assertEquals(name, 0, leg.get(leg.size() - 1).speed, 0);
            assertEquals(name, distance, leg.get(0).distance, 0);
            for (int i = 0; i < leg.size(); i++) {
                PathPoint p = leg.get(i);
                assertTrue(name, p.distance >= distance);
                distance = p.distance;
                assertTrue(name + " speed " + p.speed, p.speed >= 0 && p.speed <= config.maxSpeed);
                assertTrue(name, p.speed * p.speed * Math.abs(p.curvature) <= config.maxAccel * 1.001);
                ChassisSpeeds perInch = new ChassisSpeeds(Math.cos(p.direction), Math.sin(p.direction), p.headingRate)
                        .fieldToRobot(p.pose.heading);
                // Around a bend the chord is a little shorter than the drive, so this is an upper bound.
                double wheels = Kinematics.maxAbs(KINEMATICS.toWheels(perInch)) * p.speed;
                if (Math.abs(p.curvature) < 0.05) assertTrue(name + " wheels " + wheels, wheels <= wheelLimit * 1.001);
                if (i + 1 == leg.size()) continue;
                PathPoint next = leg.get(i + 1);
                assertTrue(name + " stops early", p.speed > 0);
                double brake = (p.speed * p.speed - next.speed * next.speed) / (2 * (next.distance - p.distance));
                assertTrue(name + " brakes at " + brake, brake <= config.maxAccel * 1.001);
            }
        }
    }

    @Test
    public void everyLegEndsAtRestWithinTheLimits() {
        assertWithinLimits("waypoints", ORIGIN.waypoints(6, deg(48, 0, 0), deg(48, 36, 90), deg(0, 36, 90)));
    }

    @Test
    public void speedSlowsForACornerAndReachesTheCapOnTheStraight() {
        double slowestInCorner = Double.MAX_VALUE;
        Path path = ORIGIN.waypoints(4, deg(60, 0, 0), deg(60, 60, 0));
        for (PathPoint p : legs(path).get(0)) {
            if (Math.abs(p.curvature) > 0.01) slowestInCorner = Math.min(slowestInCorner, p.speed);
        }
        assertEquals(config.maxSpeed, fastest(path), 0.1);
        assertTrue(slowestInCorner < 0.6 * config.maxSpeed);
    }

    @Test
    public void aSpeedCapAboveWhatTheMotorsCanDoIsIgnored() {
        config.maxSpeed = 1000;
        double forward = fastest(ORIGIN.waypoints(0, deg(120, 0, 0)));
        assertEquals(0.8 * (12 - config.kS) / config.kV, forward, 0.1);
        assertEquals(forward / Math.sqrt(2), fastest(ORIGIN.waypoints(0, deg(120, 120, 0))), 0.1);
    }

    @Test
    public void turningWhileDrivingIsSlower() {
        config.maxSpeed = 1000;
        assertTrue(fastest(ORIGIN.waypoints(0, deg(40, 0, 180))) < 0.7 * fastest(ORIGIN.waypoints(0, deg(40, 0, 0))));
    }

    @Test
    public void turnInPlaceAndReversalStartNewLegs() {
        List<List<PathPoint>> turn = legs(ORIGIN.waypoints(6, deg(24, 0, 0), deg(24, 0, 180), deg(0, 0, 180)));
        assertEquals(3, turn.size());
        assertEquals(1, turn.get(1).size());
        assertEquals(Math.PI, turn.get(1).get(0).pose.heading, 1e-9);
        assertEquals(0, turn.get(1).get(0).speed, 0);
        assertEquals(2, legs(ORIGIN.waypoints(6, deg(24, 0, 0), deg(0, 0, 0))).size());
    }

    @Test
    public void distanceKeepsCountingAcrossLegs() {
        List<List<PathPoint>> legs = legs(ORIGIN.waypoints(6, deg(24, 0, 0), deg(24, 0, 90), deg(0, 0, 90)));
        assertEquals(0, legs.get(0).get(0).distance, 0);
        assertEquals(24, legs.get(1).get(0).distance, 1e-9);
        assertEquals(24, legs.get(2).get(0).distance, 1e-9);
        assertEquals(48, Profile.endOf(legs), 1e-9);
    }

    @Test
    public void headingRateIsTheTurnPerInch() {
        for (PathPoint p : legs(ORIGIN.waypoints(0, deg(40, 0, 90))).get(0)) {
            assertEquals(Math.PI / 2 / 40, p.headingRate, 1e-9);
        }
    }

    @Test
    public void curvatureIsOneOverTheRadiusAndPositiveToTheLeft() {
        for (int side : new int[]{1, -1}) {
            Path path = ORIGIN.then(t -> new Vector2d(30 * Math.sin(t * Math.PI / 2),
                    side * (30 - 30 * Math.cos(t * Math.PI / 2))), Heading.tangent());
            List<PathPoint> leg = legs(path).get(0);
            assertEquals(30 * Math.PI / 2, Profile.endOf(legs(path)), 0.01 * 30 * Math.PI / 2);
            for (PathPoint p : leg) assertEquals(side / 30.0, p.curvature, 0.01 / 30);
        }
    }

    @Test
    public void aCurveThatDoublesBackIsNotTakenAtSpeed() {
        // Drives past the end and comes back along the same line.
        Path path = ORIGIN.bezierTo(Heading.hold(), new Vector2d(80, 0), new Vector2d(0, 0));
        assertWithinLimits("doubles back", path);
        double slowest = Double.MAX_VALUE;
        for (PathPoint p : legs(path).get(0)) {
            if (p.pose.x > 38) slowest = Math.min(slowest, p.speed);
        }
        assertTrue("turned around at " + slowest, slowest < 0.25 * config.maxSpeed);
    }

    @Test
    public void aTinyLoopStillHasASpeed() {
        Vector2d[] outAndBack = {new Vector2d(0.4, 0), new Vector2d(0, 0)};
        assertWithinLimits("only a loop", ORIGIN.splineTo(Heading.hold(), outAndBack));
        Path path = ORIGIN.splineTo(Heading.linearTo(1), outAndBack).lineTo(Heading.hold(), new Vector2d(-20, 0));
        assertWithinLimits("loop then line", path);
        assertEquals(1, legs(path).get(0).get(0).pose.heading, 1e-9);
    }

    @Test
    public void anEmptyPathIsOnePointAtRest() {
        List<List<PathPoint>> legs = legs(Path.from(new Pose2d(3, 4, 5)));
        assertEquals(1, legs.size());
        assertEquals(1, legs.get(0).size());
        assertEquals(3, legs.get(0).get(0).pose.x, 0);
        assertEquals(0, legs.get(0).get(0).speed, 0);
    }

    @Test
    public void everyRandomPathStaysWithinTheLimits() {
        Random random = new Random(76107);
        for (int n = 0; n < 500; n++) {
            config.maxSpeed = 20 + 180 * random.nextDouble();
            config.maxAccel = 20 + 200 * random.nextDouble();
            assertWithinLimits("path " + n, RandomPath.next(random));
        }
    }
}
