package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Heading;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Vector2d;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** Plans the speed at every point of a path. The path is split into legs that start and end at rest. */
final class Profile {
    private Profile() {}

    static List<List<PathPoint>> legs(Path path, FollowerConfig config, DriveFeedforward feedforward) {
        List<List<PathPoint>> legs = new ArrayList<>();
        List<Pose2d> poses = new ArrayList<>();
        List<Integer> segments = new ArrayList<>();
        for (Path.Segment segment : path.segments()) {
            if (segment.fromRest && !poses.isEmpty()) {
                legs.add(leg(poses, segments, endOf(legs), config, feedforward));
                poses.clear();
                segments.clear();
            }
            // Within a leg, a segment's first pose repeats the last pose of the one before it.
            for (int i = poses.isEmpty() ? 0 : 1; i < segment.poses.size(); i++) {
                Pose2d pose = segment.poses.get(i);
                int last = poses.size() - 1;
                if (last >= 0 && pose.distanceTo(poses.get(last)) < 1e-6) {
                    // A loop shorter than the sample spacing. Speed needs some distance between points.
                    poses.set(last, pose);
                    continue;
                }
                poses.add(pose);
                segments.add(segment.index);
            }
        }
        if (poses.isEmpty()) {
            poses.add(path.end());
            segments.add(0);
        }
        legs.add(leg(poses, segments, endOf(legs), config, feedforward));
        return legs;
    }

    static double endOf(List<List<PathPoint>> legs) {
        if (legs.isEmpty()) return 0;
        List<PathPoint> last = legs.get(legs.size() - 1);
        return last.get(last.size() - 1).distance;
    }

    private static List<PathPoint> leg(List<Pose2d> poses, List<Integer> segments, double startDistance,
                                       FollowerConfig config, DriveFeedforward feedforward) {
        int n = poses.size();
        PathPoint[] points = new PathPoint[n];
        if (n == 1) {
            Pose2d pose = poses.get(0);
            points[0] = new PathPoint(pose, segments.get(0), startDistance, pose.heading, 0, 0, 0);
            return Arrays.asList(points);
        }

        double[] distance = new double[n];
        for (int i = 1; i < n; i++) distance[i] = distance[i - 1] + poses.get(i - 1).distanceTo(poses.get(i));

        double nextSpeed = 0;
        for (int i = n - 1; i >= 0; i--) {
            int from = Math.max(i - 1, 0);
            int to = Math.min(i + 1, n - 1);
            Pose2d before = poses.get(from);
            Pose2d after = poses.get(to);
            double span = distance[to] - distance[from];
            double headingRate = Heading.turn(before.heading, after.heading) / span;
            double curvature = (curvature(poses, i - 1) + curvature(poses, i) + curvature(poses, i + 1)) / 3;
            ChassisSpeeds direction = new ChassisSpeeds(
                    (after.x - before.x) / span, (after.y - before.y) / span, headingRate)
                    .fieldToRobot(poses.get(i).heading);

            double limit = Math.min(config.maxSpeed, feedforward.maxSpeed(direction));
            limit = Math.min(limit, DriveFeedforward.approachSpeed(
                    distance[n - 1] - distance[i], config.positionKp, config.maxAccel));
            if (Math.abs(curvature) > 1e-9) limit = Math.min(limit, Math.sqrt(config.maxAccel / Math.abs(curvature)));
            double brake = feedforward.maxAccel(direction, 0);
            double toNext = distance[to] - distance[i];
            nextSpeed = Math.min(limit, Math.sqrt(nextSpeed * nextSpeed + 2 * brake * toNext));

            points[i] = new PathPoint(poses.get(i), segments.get(i), startDistance + distance[i],
                    after.position().minus(before.position()).angle(), curvature, headingRate, nextSpeed);
        }
        return Arrays.asList(points);
    }

    /** 1 / turn radius around a pose, positive when the path bends left. Large where it doubles back. */
    private static double curvature(List<Pose2d> poses, int i) {
        if (poses.size() < 3) return 0;
        i = Math.max(1, Math.min(poses.size() - 2, i));
        Pose2d a = poses.get(i - 1);
        Pose2d b = poses.get(i);
        Pose2d c = poses.get(i + 1);
        Vector2d in = b.position().minus(a.position());
        Vector2d out = c.position().minus(b.position());
        double turn = Math.atan2(in.x * out.y - in.y * out.x, in.x * out.x + in.y * out.y);
        double length = (in.norm() + out.norm()) / 2;
        return length < 1e-9 ? 0 : turn / length;
    }
}
