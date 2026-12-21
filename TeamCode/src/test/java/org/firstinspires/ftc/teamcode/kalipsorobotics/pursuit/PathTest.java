package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Arrays;
import java.util.List;

public class PathTest {
    private final Kinematics kinematics = new MecanumKinematics(232, 264);
    private final DriveFeedforward feedforward = SimRobot.FORWARD;

    private Path path(Pose2d... waypoints) {
        return Path.fromWaypoints(Arrays.asList(waypoints), feedforward, kinematics);
    }

    @Test
    public void everyLegEndsAtRestAndNeverBrakesHarderThanTheLimit() {
        Path path = path(new Pose2d(0, 0, 0), new Pose2d(1200, 0, 0), new Pose2d(1200, 900, Math.PI / 2));
        for (List<PathPoint> leg : path.legs()) {
            assertEquals(0, leg.get(leg.size() - 1).speed, 0);
            for (int i = 0; i + 1 < leg.size(); i++) {
                PathPoint a = leg.get(i);
                PathPoint b = leg.get(i + 1);
                assertTrue(b.distance - a.distance <= DriveConstants.SAMPLE_SPACING_MM + 1e-6);
                double decel = (a.speed * a.speed - b.speed * b.speed) / (2 * (b.distance - a.distance));
                assertTrue("decel " + decel, decel <= DriveConstants.MAX_ACCEL_MM_S2 * 1.001);
                assertTrue(a.speed > 0);
            }
        }
    }

    @Test
    public void speedStaysUnderTheMotorAndCorneringLimits() {
        Path path = path(new Pose2d(0, 0, 0), new Pose2d(1500, 0, 0), new Pose2d(1500, 1500, 0));
        double fastest = 0;
        double slowestInCorner = Double.MAX_VALUE;
        for (PathPoint p : path.legs().get(0)) {
            fastest = Math.max(fastest, p.speed);
            if (Math.abs(p.curvature) > 1e-4) {
                assertTrue(p.speed * p.speed * Math.abs(p.curvature) <= DriveConstants.MAX_ACCEL_MM_S2 * 1.001);
                slowestInCorner = Math.min(slowestInCorner, p.speed);
            }
        }
        assertEquals(DriveConstants.MAX_SPEED_MM_S, fastest, 1);
        assertTrue(slowestInCorner < fastest);
    }

    @Test
    public void aSpeedCapAboveWhatTheMotorsCanDoIsIgnored() {
        double saved = DriveConstants.MAX_SPEED_MM_S;
        DriveConstants.MAX_SPEED_MM_S = 10000;
        try {
            double fastestForward = 0;
            for (PathPoint p : path(new Pose2d(0, 0, 0), new Pose2d(3000, 0, 0)).legs().get(0)) {
                fastestForward = Math.max(fastestForward, p.speed);
            }
            double fastestDiagonal = 0;
            for (PathPoint p : path(new Pose2d(0, 0, 0), new Pose2d(3000, 3000, 0)).legs().get(0)) {
                fastestDiagonal = Math.max(fastestDiagonal, p.speed);
            }
            assertEquals(0.8 * (12 - SimRobot.FORWARD.kS) / SimRobot.FORWARD.kV, fastestForward, 1);
            assertEquals(fastestForward / Math.sqrt(2), fastestDiagonal, 1);
        } finally {
            DriveConstants.MAX_SPEED_MM_S = saved;
        }
    }

    @Test
    public void cornerIsRoundedButTheEndsAreExact() {
        List<PathPoint> leg = path(new Pose2d(0, 0, 0), new Pose2d(1000, 0, 0), new Pose2d(1000, 1000, 0)).legs().get(0);
        double closestToCorner = Double.MAX_VALUE;
        for (PathPoint p : leg) {
            closestToCorner = Math.min(closestToCorner, p.pose.distanceTo(new Pose2d(1000, 0, 0)));
        }
        assertTrue(closestToCorner > 10);
        assertTrue(closestToCorner < DriveConstants.LOOKAHEAD_MM);
        assertEquals(0, leg.get(0).pose.distanceTo(new Pose2d(0, 0, 0)), 1e-9);
        assertEquals(0, leg.get(leg.size() - 1).pose.distanceTo(new Pose2d(1000, 1000, 0)), 1e-9);
    }

    @Test
    public void turnInPlaceAndReversalStartNewLegs() {
        Path turn = path(new Pose2d(0, 0, 0), new Pose2d(600, 0, 0), new Pose2d(600, 0, Math.PI), new Pose2d(0, 0, Math.PI));
        assertEquals(3, turn.legs().size());
        assertEquals(1, turn.legs().get(1).size());
        assertEquals(Math.PI, turn.legs().get(1).get(0).pose.heading, 1e-9);

        Path outAndBack = path(new Pose2d(0, 0, 0), new Pose2d(600, 0, 0), new Pose2d(0, 0, 0));
        assertEquals(2, outAndBack.legs().size());
    }

    @Test
    public void headingChangesEvenlyAlongALeg() {
        List<PathPoint> leg = path(new Pose2d(0, 0, 0), new Pose2d(1000, 0, Math.PI / 2)).legs().get(0);
        PathPoint middle = leg.get(leg.size() / 2);
        assertEquals(Math.PI / 2 * middle.distance / 1000, middle.pose.heading, 1e-6);
        assertEquals(Math.PI / 2 / 1000, middle.headingRate, 1e-9);
    }
}
