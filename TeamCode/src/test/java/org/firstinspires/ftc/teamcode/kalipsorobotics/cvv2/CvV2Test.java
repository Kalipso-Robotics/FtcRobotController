package org.firstinspires.ftc.teamcode.kalipsorobotics.cvv2;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.BallInformation;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.Raytracer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.VisionConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.VisionRecognition;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Random;

public class CvV2Test {
    private static final BallInformation.Type RED = BallInformation.Type.RED;
    private static final Position LOOK = new Position(300, 900, 0);

    // ---- DetectionModel ----

    @Test
    public void projectionInvertsTheRaytracer() {
        Position pose = new Position(500, 700, 0.3);
        Point ball = new Position(1100, 150, 0).toNewFrame(pose).toPoint(); // 1.1 m ahead, a bit right
        double[] px = DetectionModel.project(ball.getX(), ball.getY(), pose);
        assertNotNull(px);
        float u = (float) px[0], v = (float) px[1];
        VisionRecognition box = new VisionRecognition("pollen", 1f, u - 3, v - 3, u + 3, v + 3,
                VisionConfig.POLLEN_DIAMETER_MM);
        Point back = new Raytracer(VisionConfig.ARDUCAM).fieldPos(box, 0, pose);
        assertNotNull(back);
        assertEquals(0, Point.distance(ball, back), 5);
    }

    @Test
    public void pdIsZeroBehindAndPositiveAhead() {
        assertEquals(0, DetectionModel.pD(-500, 900, LOOK, 0), 1e-9);
        assertTrue(DetectionModel.pD(1100, 900, LOOK, 0) > 0.5);
        assertTrue(DetectionModel.pD(1100, 900, LOOK, 6) < DetectionModel.pD(1100, 900, LOOK, 0)); // blur
    }

    @Test
    public void rangeNoiseGrowsWithDistanceAlongTheRay() {
        double[] near = DetectionModel.R(800, 900, LOOK), far = DetectionModel.R(2000, 900, LOOK);
        assertTrue(far[0] > 4 * near[0]);   // range (x here) grows ~d^2
        assertTrue(far[0] > far[2]);        // and more along the ray than across it
    }

    // ---- Bernoulli ----

    @Test
    public void missInViewLowersR_outOfViewUnchanged_hitRaises() {
        BallTracker tr = new BallTracker();
        BallTracker.Track seen = tr.add(0.8, 1100, 900, 30, RED);
        BallTracker.Track behind = tr.add(0.8, -400, 900, 30, RED);
        tr.update(Collections.<BallInformation>emptyList(), LOOK, 0, 0);
        assertTrue(seen.r < 0.8);
        assertEquals(0.8, behind.r, 1e-9);

        double before = seen.r;
        tr.update(Collections.singletonList(new BallInformation(1105, 905, RED, 0.9f, Double.NaN)), LOOK, 0, 0);
        assertTrue(seen.r > before);
        assertEquals(2, tr.getTracks().size()); // associated, not a birth
    }

    @Test
    public void repeatedMissesKillATrack_birthNeedsTwoFrames() {
        BallTracker tr = new BallTracker();
        List<BallInformation> z = Collections.singletonList(new BallInformation(1200, 800, RED, 1f, Double.NaN));
        tr.update(z, LOOK, 0, 0);
        assertEquals(1, tr.getTracks().size());
        assertFalse(tr.getTracks().get(0).isConfirmed());
        tr.update(z, LOOK, 0, 100);
        assertTrue(tr.getTracks().get(0).isConfirmed());
        for (int i = 0; i < 10; i++) {
            tr.update(Collections.<BallInformation>emptyList(), LOOK, 0, 200 + 100 * i);
        }
        assertTrue(tr.getTracks().isEmpty());
    }

    @Test
    public void existenceFormulaLimits() {
        assertEquals(0.5, BallTracker.existenceUpdate(0.5, 0), 1e-12);   // pD = 0: no change
        assertEquals(0, BallTracker.existenceUpdate(0.5, 1), 1e-12);     // certain miss
        assertTrue(BallTracker.existenceUpdate(0.5, -10) > 0.9);         // strong hit
    }

    // ---- Hungarian ----

    @Test
    public void hungarianMatchesBruteForce() {
        Random rng = new Random(1);
        for (int trial = 0; trial < 200; trial++) {
            int rows = 1 + rng.nextInt(6), cols = 1 + rng.nextInt(6);
            double[][] c = new double[rows][cols];
            for (double[] row : c) {
                for (int j = 0; j < cols; j++) {
                    row[j] = rng.nextDouble() < 0.2 ? Hungarian.FORBIDDEN : rng.nextDouble() * 10;
                }
            }
            int[] a = Hungarian.solve(c);
            double[] best = {Double.POSITIVE_INFINITY};
            int[] bestCount = {0};
            brute(c, 0, new boolean[cols], 0, 0, best, bestCount);
            int count = 0;
            double total = 0;
            for (int i = 0; i < rows; i++) {
                if (a[i] >= 0) {
                    count++;
                    total += c[i][a[i]];
                }
            }
            assertEquals("matched count, trial " + trial, bestCount[0], count);
            assertEquals("cost, trial " + trial, best[0], total, 1e-6);
        }
    }

    /** Max-cardinality, then min-cost, over all partial matchings without forbidden pairs. */
    private static void brute(double[][] c, int i, boolean[] used, int count, double cost, double[] best, int[] bestCount) {
        if (i == c.length) {
            if (count > bestCount[0] || (count == bestCount[0] && cost < best[0])) {
                bestCount[0] = count;
                best[0] = cost;
            }
            return;
        }
        brute(c, i + 1, used, count, cost, best, bestCount);
        for (int j = 0; j < c[0].length; j++) {
            if (!used[j] && c[i][j] < Hungarian.FORBIDDEN) {
                used[j] = true;
                brute(c, i + 1, used, count + 1, cost + c[i][j], best, bestCount);
                used[j] = false;
            }
        }
    }

    // ---- planner ----

    private static List<BallTracker.Track> tracks(BallTracker tr, double[][] xy) {
        for (double[] p : xy) {
            tr.add(0.9, p[0], p[1], 20, RED);
        }
        return tr.getTracks();
    }

    @Test
    public void twoLeftTwoRightIsOneTrip() {
        List<BallTracker.Track> t = tracks(new BallTracker(),
                new double[][]{{1000, 600}, {1150, 600}, {1000, 1200}, {1150, 1200}});
        PickupRoutePlanner.Plan plan = new PickupRoutePlanner(null, AllianceColor.RED).plan(t, LOOK, 4, 20, null);
        assertEquals(4, plan.balls); // all four in one trip (V1 takes one pair, then can no longer see the other)
        assertTrue(plan.steps.get(0).ids.length >= 2); // starts with a swath, not ball by ball
        for (PickupRoutePlanner.Step s : plan.steps) {
            assertTrue(s.ids.length >= 1);
        }
    }

    @Test
    public void exitPullsTheRouteToEndNearIt() {
        BallTracker tr = new BallTracker();
        List<BallTracker.Track> t = tracks(tr, new double[][]{{900, 400}, {900, 1500}}); // A nearer, B farther
        int a = t.get(0).id;
        Position robot = new Position(900, 900, 0);
        PickupRoutePlanner planner = new PickupRoutePlanner(null, AllianceColor.RED);
        PickupRoutePlanner.Plan free = planner.plan(t, robot, 4, 20, null);
        assertEquals(a, free.steps.get(0).ids[0]); // nearest first
        PickupRoutePlanner.Plan toExit = planner.plan(t, robot, 4, 20, Collections.singletonList(new Point(900, 50)));
        assertEquals(a, toExit.steps.get(1).ids[0]); // ends at A, next to the exit
    }

    @Test
    public void budgetAndRoomAreRespected() {
        List<BallTracker.Track> t = tracks(new BallTracker(), new double[][]{{1000, 600}, {1600, 1300}, {1000, 1500}});
        PickupRoutePlanner planner = new PickupRoutePlanner(null, AllianceColor.RED);
        assertEquals(1, planner.plan(t, LOOK, 1, 20, null).balls);
        PickupRoutePlanner.Plan tight = planner.plan(t, LOOK, 4, 1.5, null);
        assertTrue(tight.routeS <= 1.5);
        assertTrue(tight.balls < 3);
    }

    @Test
    public void opponentBallBlocksTheSwathThroughIt() {
        BallTracker tr = new BallTracker();
        tracks(tr, new double[][]{{1000, 900}, {1300, 900}});
        tr.add(0.9, 1150, 900, 20, BallInformation.Type.BLUE); // between them
        PickupRoutePlanner.Plan plan = new PickupRoutePlanner(null, AllianceColor.RED).plan(tr.getTracks(), LOOK, 4, 20, null);
        for (PickupRoutePlanner.Step s : plan.steps) {
            assertEquals(1, s.ids.length);
        }
    }

    @Test
    public void dpMatchesBruteForce() {
        Random rng = new Random(7);
        PickupRoutePlanner planner = new PickupRoutePlanner(null, AllianceColor.RED);
        List<Point> exits = Collections.singletonList(new Point(400, 2400));
        for (int trial = 0; trial < 60; trial++) {
            BallTracker tr = new BallTracker();
            int n = 2 + rng.nextInt(5);
            for (int i = 0; i < n; i++) {
                tr.add(0.55 + 0.4 * rng.nextDouble(), 700 + 900 * rng.nextDouble(), 400 + 1000 * rng.nextDouble(), 20,
                        rng.nextBoolean() ? RED : BallInformation.Type.YELLOW);
            }
            int room = 1 + rng.nextInt(4);
            double budget = 2 + 6 * rng.nextDouble();
            PickupRoutePlanner.Plan plan = planner.plan(tr.getTracks(), LOOK, room, budget, exits);
            PickupRoutePlanner.Problem pr = planner.build(tr.getTracks(), LOOK.toPoint());
            double best = bruteRoute(planner, pr, LOOK.toPoint(), -1, 0, 0, room, budget, exits);
            assertEquals("trial " + trial, best, plan.isEmpty() ? 0 : plan.score, 1e-9);
        }
    }

    /** Every sequence of traversals that each take something new: best score. */
    private static double bruteRoute(PickupRoutePlanner planner, PickupRoutePlanner.Problem pr, Point robot, int last,
                                     int mask, double time, int room, double budget, List<Point> exits) {
        double best = 0;
        if (last >= 0) {
            double e = planner.exitS(pr.p(pr.tExit.get(last)), exits);
            if (time + e <= budget) {
                double v = 0;
                for (int i = 0; i < pr.balls.size(); i++) {
                    if ((mask & (1 << i)) != 0) {
                        v += pr.value[i];
                    }
                }
                best = PickupRoutePlanner.scoreOf(v, time, e);
            }
        }
        for (int k = 0; k < pr.k(); k++) {
            int add = pr.tMask.get(k);
            if ((add & ~mask) == 0 || Integer.bitCount(mask | add) > room) {
                continue;
            }
            Point from = last < 0 ? robot : pr.p(pr.tExit.get(last));
            double t = time + pr.legS(from, k);
            if (t <= budget) {
                best = Math.max(best, bruteRoute(planner, pr, robot, k, mask | add, t, room, budget, exits));
            }
        }
        return best;
    }

    @Test
    public void hysteresisDoesNotDitherOnNoise() {
        // Two equal balls either side, room for one: the best choice flips on noise, the kept plan must not.
        Random rng = new Random(3);
        Position robot = new Position(900, 900, 0);
        PickupRoutePlanner planner = new PickupRoutePlanner(null, AllianceColor.RED);
        BallTracker tr = new BallTracker();
        List<BallTracker.Track> t = tracks(tr, new double[][]{{900, 400}, {900, 1400}});
        PickupRoutePlanner.Plan current = planner.plan(t, robot, 1, 20, null);
        int flips = 0, switches = 0, first = current.steps.get(0).ids[0];
        for (int i = 0; i < 100; i++) {
            for (BallTracker.Track track : t) {
                track.x = 900 + 10 * rng.nextGaussian();
                track.y = (track.id == t.get(0).id ? 400 : 1400) + 10 * rng.nextGaussian();
                track.r = 0.9 + 0.02 * rng.nextGaussian();
            }
            PickupRoutePlanner.Plan next = planner.plan(t, robot, 1, 20, null);
            if (next.steps.get(0).ids[0] != first) {
                flips++;
            }
            if (PickupRoutePlanner.shouldSwitch(planner.rescore(current, t, robot, null), next.score)) {
                switches++;
            }
        }
        assertTrue("scenario must be a real tie", flips > 0);
        assertEquals(0, switches);
    }
}
