package org.firstinspires.ftc.teamcode.kalipsorobotics.cvv2;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.ClusterDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.sim.BallMemory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.BallCluster;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.BallInformation;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Monte Carlo: V1 (look once, chooseBest, one pass) vs V2 (tracker + route DP + replan after each step) on random tip
 * scatters, with detector misses (pD), position noise (R), wrong colours and false positives. Straight-line driving,
 * same time model for both. Prints the table; asserts V2 is not worse on points.
 * Run: ./gradlew :TeamCode:testDebugUnitTest --tests '*CvV2BenchmarkTest*' -i | grep CvV2Bench
 */
public class CvV2BenchmarkTest {
    private static final int RUNS = 1000;
    private static final Position LOOK = new Position(300, 900, 0);
    private static final List<Point> EXITS = Collections.singletonList(new Point(400, 2400));
    private static final double PASS_BEFORE_MM = 200; // intake already running this far before the first ball

    static final class Ball {
        final Point p;
        final BallInformation.Type type;

        Ball(Point p, BallInformation.Type type) {
            this.p = p;
            this.type = type;
        }

        int points() {
            return type == BallInformation.Type.RED ? 2 : type == BallInformation.Type.YELLOW ? 1 : 0;
        }

        boolean good() {
            return points() > 0;
        }
    }

    static final class Result {
        double points, time;
        boolean all;
    }

    @Test
    public void v2BeatsV1() {
        Random seeds = new Random(2026);
        double[] v1 = new double[3], v2 = new double[3];
        for (int run = 0; run < RUNS; run++) {
            long seed = seeds.nextLong();
            List<Ball> field = scatter(new Random(seed));
            Result a = runV1(copy(field), new Random(seed + 1));
            Result b = runV2(copy(field), new Random(seed + 1));
            v1[0] += a.points; v1[1] += a.time; v1[2] += a.all ? 1 : 0;
            v2[0] += b.points; v2[1] += b.time; v2[2] += b.all ? 1 : 0;
        }
        String table = String.format(Locale.US,
                "CvV2Bench runs=%d%n  V1: points/trip=%.2f  trip=%.2fs  allReachable=%.0f%%%n  V2: points/trip=%.2f  trip=%.2fs  allReachable=%.0f%%",
                RUNS, v1[0] / RUNS, v1[1] / RUNS, 100 * v1[2] / RUNS, v2[0] / RUNS, v2[1] / RUNS, 100 * v2[2] / RUNS);
        System.out.println(table);
        assertTrue(table, v2[0] >= v1[0]);
    }

    @Test
    public void twoLeftTwoRight() {
        List<Ball> field = new ArrayList<>();
        for (double[] p : new double[][]{{1000, 600}, {1150, 600}, {1000, 1200}, {1150, 1200}}) {
            field.add(new Ball(new Point(p[0], p[1]), BallInformation.Type.RED));
        }
        Result a = runV1(copy(field), new Random(5)), b = runV2(copy(field), new Random(5));
        System.out.printf(Locale.US, "CvV2Bench 2L/2R: V1 %.0f pts %.2fs, V2 %.0f pts %.2fs%n", a.points, a.time, b.points, b.time);
        assertTrue(b.points > a.points);
    }

    // ---- scenario ----

    static List<Ball> scatter(Random rng) {
        List<Ball> balls = new ArrayList<>();
        int piles = 1 + rng.nextInt(3), n = 2 + rng.nextInt(5);
        Point[] centers = new Point[piles];
        for (int i = 0; i < piles; i++) {
            centers[i] = new Point(900 + 700 * rng.nextDouble(), 450 + 900 * rng.nextDouble());
        }
        while (balls.size() < n) {
            Point c = centers[rng.nextInt(piles)];
            Point p = new Point(c.getX() + 150 * rng.nextGaussian(), c.getY() + 150 * rng.nextGaussian());
            boolean clear = true;
            for (Ball b : balls) {
                clear &= Point.distance(b.p, p) > 75;
            }
            if (!clear) {
                continue;
            }
            double u = rng.nextDouble();
            balls.add(new Ball(p, u < 0.5 ? BallInformation.Type.RED : u < 0.85 ? BallInformation.Type.YELLOW : BallInformation.Type.BLUE));
        }
        return balls;
    }

    /** One camera frame from pose: misses by pD, Gaussian noise by R, 10% wrong colour, Poisson clutter. */
    static List<BallInformation> frame(List<Ball> field, Position pose, Random rng) {
        List<BallInformation> z = new ArrayList<>();
        for (Ball b : field) {
            if (rng.nextDouble() >= DetectionModel.pD(b.p.getX(), b.p.getY(), pose, 0)) {
                continue;
            }
            double[] r = DetectionModel.R(b.p.getX(), b.p.getY(), pose);
            double l11 = Math.sqrt(r[0]), l21 = r[1] / l11, l22 = Math.sqrt(Math.max(1e-9, r[2] - l21 * l21));
            double g1 = rng.nextGaussian(), g2 = rng.nextGaussian();
            BallInformation.Type type = rng.nextDouble() < 0.9 ? b.type
                    : new BallInformation.Type[]{BallInformation.Type.RED, BallInformation.Type.YELLOW, BallInformation.Type.BLUE}[rng.nextInt(3)];
            z.add(new BallInformation(b.p.getX() + l11 * g1, b.p.getY() + l21 * g1 + l22 * g2, type, 0.8f, Double.NaN));
        }
        double lambda = CvV2Config.CLUTTER_PER_FRAME, l = Math.exp(-lambda), prod = rng.nextDouble();
        while (prod > l) { // Poisson(lambda) false positives
            Point p = new Point(700 + 1100 * rng.nextDouble(), 300 + 1200 * rng.nextDouble());
            if (DetectionModel.pD(p.getX(), p.getY(), pose, 0) > 0) {
                z.add(new BallInformation(p.getX(), p.getY(), BallInformation.Type.YELLOW, 0.5f, Double.NaN));
            }
            prod *= rng.nextDouble();
        }
        return z;
    }

    /** Drive a->b with the intake on: takes the real balls under the mouth, in order, up to room. */
    static List<Ball> sweep(List<Ball> field, Point a, Point b, int room) {
        double half = CvV2Config.INTAKE_MOUTH_MM / 2 - DetectionModel.ballRadius();
        List<Ball> hit = new ArrayList<>();
        for (Ball ball : field) {
            if (PickupRoutePlanner.distToSegment(ball.p, a, b) <= half) {
                hit.add(ball);
            }
        }
        Collections.sort(hit, (x, y) -> Double.compare(Point.distance(a, x.p), Point.distance(a, y.p)));
        List<Ball> taken = new ArrayList<>(hit.subList(0, Math.min(room, hit.size())));
        field.removeAll(taken);
        return taken;
    }

    private static Point along(Point from, Point to, double mm) {
        double d = Math.max(1e-9, Point.distance(from, to));
        return new Point(from.getX() + (to.getX() - from.getX()) / d * mm, from.getY() + (to.getY() - from.getY()) / d * mm);
    }

    private static Point offset(Point p, double heading, double mm) {
        return new Point(p.getX() + mm * Math.cos(heading), p.getY() + mm * Math.sin(heading));
    }

    // ---- V1: look (3 frames into BallMemory), chooseBest, one pass along robot->aim ----

    static Result runV1(List<Ball> field, Random rng) {
        int reachable = Math.min(BallCluster.INTAKE_CAPACITY, countGood(field));
        PickupRoutePlanner time = new PickupRoutePlanner(null, AllianceColor.RED);
        BallMemory memory = new BallMemory();
        for (int f = 0; f < CvV2Config.LOOK_FRAMES; f++) {
            memory.add(frame(field, LOOK, rng), 100L * f);
        }
        Result res = new Result();
        Point robot = LOOK.toPoint();
        BallCluster chosen = ClusterDetectionAction.chooseBest(memory.getBalls(), robot, AllianceColor.RED, BallCluster.INTAKE_CAPACITY);
        Point end = robot;
        int good = 0;
        if (chosen != null) {
            Point aim = ClusterDetectionAction.aimPointOf(chosen);
            double far = 0;
            for (BallInformation b : chosen.getBalls()) {
                far = Math.max(far, Point.distance(aim, b.toPoint()));
            }
            double through = far + CvV2Config.OVERSHOOT_MM;
            end = along(robot, aim, Point.distance(robot, aim) + through);
            for (Ball b : sweep(field, along(robot, aim, Point.distance(robot, aim) - PASS_BEFORE_MM), end, BallCluster.INTAKE_CAPACITY)) {
                res.points += b.points();
                good += b.good() ? 1 : 0;
            }
            res.time = time.driveS(robot, aim) + through / CvV2Config.V_INTAKE_MM_S + CvV2Config.STOP_S;
        }
        res.time += time.exitS(end, EXITS);
        res.all = good >= reachable;
        return res;
    }

    // ---- V2: tracker + plan; execute the first step; one frame from where it ended; replan ----

    static Result runV2(List<Ball> field, Random rng) {
        int reachable = Math.min(BallCluster.INTAKE_CAPACITY, countGood(field));
        PickupRoutePlanner planner = new PickupRoutePlanner(null, AllianceColor.RED);
        BallTracker tracker = new BallTracker();
        long ms = 0;
        for (int f = 0; f < CvV2Config.LOOK_FRAMES; f++, ms += 100) {
            tracker.update(frame(field, LOOK, rng), LOOK, 0, ms);
        }
        Result res = new Result();
        Position pose = LOOK;
        int room = BallCluster.INTAKE_CAPACITY, good = 0;
        for (int stop = 0; stop < CvV2Config.MAX_STOPS && room > 0; stop++) {
            PickupRoutePlanner.Plan plan = planner.plan(tracker.getTracks(), pose, room, CvV2Config.ROUTE_BUDGET_S - res.time, EXITS);
            if (plan.isEmpty()) {
                break;
            }
            PickupRoutePlanner.Step s = plan.steps.get(0);
            double heading = Double.isNaN(s.headingRad)
                    ? Math.atan2(s.entry.getY() - pose.getY(), s.entry.getX() - pose.getX()) : s.headingRad;
            Point start = offset(s.entry, heading, -PASS_BEFORE_MM), end = offset(s.exit, heading, CvV2Config.OVERSHOOT_MM);
            double t = planner.driveS(pose.toPoint(), s.entry) + PickupRoutePlanner.turnS(pose.toPoint(), s.entry, s.headingRad)
                    + (s.passMm + CvV2Config.OVERSHOOT_MM) / CvV2Config.V_INTAKE_MM_S + CvV2Config.STOP_S;
            res.time += t;
            for (Ball b : sweep(field, start, end, room)) {
                res.points += b.points();
                good += b.good() ? 1 : 0;
                room--;
            }
            // intake evidence: tracks under the swept mouth are gone; the planned ones are forgotten either way
            List<Integer> gone = new ArrayList<>();
            for (int id : s.ids) {
                gone.add(id);
            }
            for (BallTracker.Track tr : tracker.getTracks()) {
                if (PickupRoutePlanner.distToSegment(tr.mean(), start, end) <= CvV2Config.INTAKE_MOUTH_MM / 2) {
                    gone.add(tr.id);
                }
            }
            tracker.remove(gone);
            pose = new Position(end.getX(), end.getY(), heading);
            ms += (long) (t * 1000);
            tracker.update(frame(field, pose, rng), pose, 0, ms);
        }
        res.time += planner.exitS(pose.toPoint(), EXITS);
        res.all = good >= reachable;
        return res;
    }

    private static List<Ball> copy(List<Ball> field) {
        return new ArrayList<>(field);
    }

    private static int countGood(List<Ball> field) {
        int n = 0;
        for (Ball b : field) {
            n += b.good() ? 1 : 0;
        }
        return n;
    }
}
