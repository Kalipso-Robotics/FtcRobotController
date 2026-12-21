package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Waypoints turned into legs of evenly spaced samples, each with a speed limit.
 * A leg starts and ends at rest. A new leg starts where the path turns in place or reverses.
 */
public final class Path {
    private static final double SAME_POINT_MM = 1;

    private final List<List<PathPoint>> legs;

    private Path(List<List<PathPoint>> legs) {
        this.legs = legs;
    }

    public static Path fromWaypoints(List<Pose2d> waypoints, DriveFeedforward feedforward, Kinematics kinematics) {
        List<List<PathPoint>> legs = new ArrayList<>();
        List<Pose2d> leg = new ArrayList<>();
        leg.add(waypoints.get(0));
        for (int i = 1; i < waypoints.size(); i++) {
            Pose2d previous = waypoints.get(i - 1);
            Pose2d next = waypoints.get(i);
            if (previous.distanceTo(next) < SAME_POINT_MM) {
                close(legs, leg, feedforward, kinematics);
                legs.add(stationary(next));
                leg = new ArrayList<>();
                leg.add(next);
            } else if (leg.size() >= 2 && reverses(leg.get(leg.size() - 2), previous, next)) {
                close(legs, leg, feedforward, kinematics);
                leg = new ArrayList<>();
                leg.add(previous);
                leg.add(next);
            } else {
                leg.add(next);
            }
        }
        close(legs, leg, feedforward, kinematics);
        if (legs.isEmpty()) {
            legs.add(stationary(waypoints.get(0)));
        }
        return new Path(legs);
    }

    /** A path that is only its end point, used to hold a pose. */
    public static Path hold(Pose2d pose) {
        List<List<PathPoint>> legs = new ArrayList<>();
        legs.add(stationary(pose));
        return new Path(legs);
    }

    public List<List<PathPoint>> legs() {
        return legs;
    }

    public Pose2d end() {
        List<PathPoint> last = legs.get(legs.size() - 1);
        return last.get(last.size() - 1).pose;
    }

    private static List<PathPoint> stationary(Pose2d pose) {
        return Collections.singletonList(new PathPoint(pose, 0, 0, 0, 0));
    }

    private static boolean reverses(Pose2d a, Pose2d b, Pose2d c) {
        return (b.x - a.x) * (c.x - b.x) + (b.y - a.y) * (c.y - b.y) < 0;
    }

    private static void close(List<List<PathPoint>> legs, List<Pose2d> waypoints,
                              DriveFeedforward feedforward, Kinematics kinematics) {
        if (waypoints.size() >= 2) {
            legs.add(profile(sample(waypoints), feedforward, kinematics));
        }
    }

    /** Straight runs joined by a rounded cut at each corner, sampled every SAMPLE_SPACING_MM or closer. */
    private static List<Pose2d> sample(List<Pose2d> waypoints) {
        List<Pose2d> samples = new ArrayList<>();
        Pose2d from = waypoints.get(0);
        for (int i = 1; i < waypoints.size() - 1; i++) {
            Pose2d before = waypoints.get(i - 1);
            Pose2d corner = waypoints.get(i);
            Pose2d after = waypoints.get(i + 1);
            double cut = Math.min(DriveConstants.CORNER_CUT_MM,
                    Math.min(before.distanceTo(corner), corner.distanceTo(after)) / 2);
            Pose2d in = lerp(corner, before, cut / corner.distanceTo(before));
            Pose2d out = lerp(corner, after, cut / corner.distanceTo(after));
            addLine(samples, from, in);
            addCorner(samples, in, corner, out);
            from = out;
        }
        Pose2d end = waypoints.get(waypoints.size() - 1);
        addLine(samples, from, end);
        samples.add(end);
        return samples;
    }

    private static void addLine(List<Pose2d> samples, Pose2d from, Pose2d to) {
        int steps = (int) Math.ceil(from.distanceTo(to) / DriveConstants.SAMPLE_SPACING_MM);
        for (int k = 0; k < steps; k++) {
            samples.add(lerp(from, to, (double) k / steps));
        }
    }

    private static void addCorner(List<Pose2d> samples, Pose2d in, Pose2d corner, Pose2d out) {
        int steps = (int) Math.ceil((in.distanceTo(corner) + corner.distanceTo(out)) / DriveConstants.SAMPLE_SPACING_MM);
        for (int k = 0; k < steps; k++) {
            double t = (double) k / steps;
            Pose2d a = lerp(in, corner, t);
            Pose2d b = lerp(corner, out, t);
            double heading = t < 0.5 ? lerp(in, corner, 2 * t).heading : lerp(corner, out, 2 * t - 1).heading;
            samples.add(new Pose2d(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, heading));
        }
    }

    private static Pose2d lerp(Pose2d from, Pose2d to, double t) {
        return new Pose2d(from.x + (to.x - from.x) * t, from.y + (to.y - from.y) * t,
                MathFunctions.interpolateAngle(from.heading, to.heading, t));
    }

    private static List<PathPoint> profile(List<Pose2d> samples, DriveFeedforward feedforward, Kinematics kinematics) {
        int n = samples.size();
        double[] distance = new double[n];
        for (int i = 1; i < n; i++) {
            distance[i] = distance[i - 1] + samples.get(i - 1).distanceTo(samples.get(i));
        }
        double[] rawCurvature = new double[n];
        for (int i = 1; i < n - 1; i++) {
            rawCurvature[i] = curvature(samples.get(i - 1), samples.get(i), samples.get(i + 1));
        }

        double[] curvature = new double[n];
        double[] headingRate = new double[n];
        double[] speed = new double[n];
        for (int i = n - 2; i >= 0; i--) {
            Pose2d before = samples.get(Math.max(i - 1, 0));
            Pose2d after = samples.get(i + 1);
            double span = distance[i + 1] - distance[Math.max(i - 1, 0)];
            curvature[i] = (rawCurvature[Math.max(i - 1, 0)] + rawCurvature[i] + rawCurvature[i + 1]) / 3;
            headingRate[i] = MathFunctions.angleWrapRad(after.heading - before.heading) / span;
            ChassisSpeeds direction = new ChassisSpeeds(
                    (after.x - before.x) / span, (after.y - before.y) / span, headingRate[i])
                    .fieldToRobot(samples.get(i).heading);

            double cap = Math.min(feedforward.maxSpeed(kinematics, direction),
                    DriveConstants.approachSpeed(distance[n - 1] - distance[i], DriveConstants.POSITION_KP, DriveConstants.MAX_ACCEL_MM_S2));
            if (Math.abs(curvature[i]) > 1e-9) {
                cap = Math.min(cap, Math.sqrt(DriveConstants.MAX_ACCEL_MM_S2 / Math.abs(curvature[i])));
            }
            double brake = feedforward.maxAccel(kinematics, direction, 0);
            double ds = distance[i + 1] - distance[i];
            speed[i] = Math.min(cap, Math.sqrt(speed[i + 1] * speed[i + 1] + 2 * brake * ds));
        }

        List<PathPoint> points = new ArrayList<>(n);
        for (int i = 0; i < n; i++) {
            points.add(new PathPoint(samples.get(i), distance[i], curvature[i], headingRate[i], speed[i]));
        }
        return points;
    }

    private static double curvature(Pose2d a, Pose2d b, Pose2d c) {
        double cross = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        double sides = a.distanceTo(b) * b.distanceTo(c) * c.distanceTo(a);
        return sides < 1e-9 ? 0 : 2 * cross / sides;
    }
}
