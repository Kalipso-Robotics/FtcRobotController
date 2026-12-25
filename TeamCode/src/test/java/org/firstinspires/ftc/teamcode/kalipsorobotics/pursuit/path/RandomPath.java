package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path;

import java.util.Random;

/** Random mixed paths for tests. The curves always move forward, so none has a cusp. */
public final class RandomPath {
    private RandomPath() {}

    public static Path next(Random random) {
        Path path = Path.from(new Pose2d(between(random, -70, 70), between(random, -70, 70), between(random, -4, 4)));
        int parts = 1 + random.nextInt(6);
        for (int i = 0; i < parts; i++) path = grow(path, random);
        return path;
    }

    private static Path grow(Path path, Random random) {
        double forward = between(random, -Math.PI, Math.PI);
        Vector2d a = step(path.end().position(), forward, random);
        Vector2d b = step(a, forward, random);
        Vector2d c = step(b, forward, random);
        Heading heading = heading(random);
        switch (random.nextInt(6)) {
            case 0:
                return path.lineTo(heading, a);
            case 1:
                return random.nextBoolean() ? path.bezierTo(heading, a, b) : path.bezierTo(heading, a, b, c);
            case 2:
                return path.splineTo(heading, a, b, c);
            case 3:
                return path.turnTo(between(random, -4, 4));
            case 4:
                Pose2d[] points = new Pose2d[1 + random.nextInt(5)];
                for (int i = 0; i < points.length; i++) {
                    points[i] = i > 0 && random.nextInt(5) == 0
                            ? new Pose2d(points[i - 1].x, points[i - 1].y, between(random, -4, 4))
                            : new Pose2d(between(random, -70, 70), between(random, -70, 70), between(random, -4, 4));
                }
                return path.waypoints(between(random, 0, 15), points);
            default:
                Vector2d start = path.end().position();
                double radius = between(random, 8, 40);
                double angle = between(random, 0.5, 6) * (random.nextBoolean() ? 1 : -1);
                double power = between(random, 1, 6);
                return path.then(t -> {
                    double turned = angle * Math.pow(t, power);
                    return start.plus(new Vector2d(radius * (Math.cos(forward + turned) - Math.cos(forward)),
                            radius * (Math.sin(forward + turned) - Math.sin(forward))));
                }, heading);
        }
    }

    private static Heading heading(Random random) {
        switch (random.nextInt(5)) {
            case 0:
                return Heading.hold();
            case 1:
                return Heading.linearTo(between(random, -4, 4));
            case 2:
                return Heading.tangent();
            case 3:
                return Heading.tangent().plus(between(random, -4, 4));
            default:
                return Heading.facing(1000, between(random, -1000, 1000));
        }
    }

    private static Vector2d step(Vector2d from, double forward, Random random) {
        double direction = forward + between(random, -0.7, 0.7);
        double length = between(random, 12, 40);
        return from.plus(new Vector2d(Math.cos(direction), Math.sin(direction)).times(length));
    }

    private static double between(Random random, double low, double high) {
        return low + (high - low) * random.nextDouble();
    }
}
