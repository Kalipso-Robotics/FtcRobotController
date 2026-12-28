package org.firstinspires.ftc.teamcode.kalipsorobotics.cvv2;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.PathPlanning;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.BallCluster;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.BallInformation;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;

import java.util.ArrayList;
import java.util.Collections;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Set;

/**
 * Which balls to take, in which order, as a capacitated orienteering problem with a fixed end region,
 * solved exactly by Held-Karp dynamic programming (Held & Karp 1962; Golden et al. 1987; Vansteenwegen et al. 2011).
 *
 * Nodes are intake swaths: every single ball, plus for each pair within L_MAX the strip of width
 * (mouth - ball diameter) along the pair's line (every ball in the strip is taken in one pass). Each swath can
 * be driven from either end. The DP tracks balls, not nodes, so overlapping swaths are fine:
 *   T[mask][k] = least time to have taken ball set mask, ending after traversal k
 *   T[mask | balls(k')][k'] = min(T[mask][k] + travel(exit_k -> entry_k') + turn + pass_k' + STOP)
 * Feasible when T + min_E travel(exit_k -> E) <= budget (it must still reach the exit: the shoot point).
 * score = sum_i r_i points_i - EPS (T + (1 + EXIT_WEIGHT) t_exit), count(mask) <= room. O(2^N K^2).
 */
public class PickupRoutePlanner {

    /** One pass: drive to entry (from APPROACH_MM before it, along heading for a swath), through to exit. */
    public static final class Step {
        public final int[] ids;           // track ids taken in this pass
        public final int entryId, exitId; // the first and last ball along the pass
        public final Point entry, exit;
        /** Direction of the pass, rad; NaN for a single ball (approach from wherever). */
        public final double headingRad;
        public final double passMm;

        Step(int[] ids, int entryId, int exitId, Point entry, Point exit, double headingRad) {
            this.ids = ids;
            this.entryId = entryId;
            this.exitId = exitId;
            this.entry = entry;
            this.exit = exit;
            this.headingRad = headingRad;
            this.passMm = Point.distance(entry, exit);
        }

        @Override
        public String toString() {
            StringBuilder s = new StringBuilder("[");
            for (int i = 0; i < ids.length; i++) {
                s.append(i == 0 ? "#" : ",#").append(ids[i]);
            }
            return s.append(String.format(Locale.US, " (%.0f,%.0f)->(%.0f,%.0f)]",
                    entry.getX(), entry.getY(), exit.getX(), exit.getY())).toString();
        }
    }

    public static final class Plan {
        public final List<Step> steps;
        public final double routeS, exitS, value, score;
        public final int balls;

        Plan(List<Step> steps, double routeS, double exitS, double value, int balls) {
            this.steps = Collections.unmodifiableList(steps);
            this.routeS = routeS;
            this.exitS = exitS;
            this.value = value;
            this.balls = balls;
            this.score = scoreOf(value, routeS, exitS);
        }

        public boolean isEmpty() {
            return steps.isEmpty();
        }

        @Override
        public String toString() {
            return String.format(Locale.US, "Plan{%s balls=%d E[pts]=%.2f route=%.2fs exit=%.2fs score=%.3f}",
                    steps, balls, value, routeS, exitS, score);
        }
    }

    static final Plan EMPTY = new Plan(new ArrayList<Step>(), 0, 0, 0, 0);

    private final PathPlanning paths; // null = straight lines
    private final AllianceColor alliance;

    public PickupRoutePlanner(PathPlanning paths, AllianceColor alliance) {
        this.paths = paths;
        this.alliance = alliance;
    }

    // ---- the problem, built from the tracks (package-visible so the tests can brute-force it) ----

    /** Candidate balls (index 0..n-1), poison balls, and every traversal. */
    final class Problem {
        final List<BallTracker.Track> balls = new ArrayList<>();
        final List<BallTracker.Track> poison = new ArrayList<>();
        double[] value;
        // traversals
        final List<Integer> tMask = new ArrayList<>();
        final List<Integer> tEntry = new ArrayList<>(), tExit = new ArrayList<>(); // ball index
        final List<Double> tHead = new ArrayList<>();

        int k() {
            return tMask.size();
        }

        Point p(int ball) {
            return balls.get(ball).mean();
        }

        double passS(int k) {
            return Point.distance(p(tEntry.get(k)), p(tExit.get(k))) / CvV2Config.V_INTAKE_MM_S + CvV2Config.STOP_S;
        }

        /** Drive from a point (arriving along the leg) into traversal k, including the pass. */
        double legS(Point from, int k) {
            Point entry = p(tEntry.get(k));
            return driveS(from, entry) + turnS(from, entry, tHead.get(k)) + passS(k);
        }
    }

    Problem build(List<BallTracker.Track> tracks, Point robot) {
        Problem pr = new Problem();
        BallInformation.Type ours = BallCluster.allianceType(alliance);
        BallInformation.Type theirs = BallCluster.opponentType(alliance);
        List<BallTracker.Track> good = new ArrayList<>();
        for (BallTracker.Track t : tracks) {
            if (!t.isConfirmed()) {
                continue;
            }
            if (t.type() == theirs) {
                pr.poison.add(t); // never sweep an opponent ball in (V1's group rule)
            } else if (t.x < FieldConfig.MIDLINE_X) { // ponytail: AUTO-only side rule, same as V1 chooseBest
                good.add(t);
            }
        }
        // Top N by expected points per mm (ponytail: N_MAX cap keeps 2^N K^2 small; nearer/better balls win)
        Collections.sort(good, (a, b) -> Double.compare(
                points(b) / (1 + Point.distance(robot, b.mean())), points(a) / (1 + Point.distance(robot, a.mean()))));
        int n = Math.min(CvV2Config.N_MAX, good.size());
        pr.balls.addAll(good.subList(0, n));
        pr.value = new double[n];
        for (int i = 0; i < n; i++) {
            pr.value[i] = pr.balls.get(i).r * points(pr.balls.get(i));
        }

        Set<Integer> seen = new HashSet<>();
        for (int i = 0; i < n; i++) {
            if (!poisonNear(pr, pr.p(i), pr.p(i))) {
                addTraversal(pr, 1 << i, i, i, Double.NaN);
            }
        }
        double halfW = (CvV2Config.INTAKE_MOUTH_MM - 2 * DetectionModel.ballRadius()) / 2;
        for (int i = 0; i < n; i++) {
            for (int j = i + 1; j < n; j++) {
                Point a = pr.p(i), b = pr.p(j);
                double len = Point.distance(a, b);
                if (len > CvV2Config.L_MAX_MM || len < 1) {
                    continue;
                }
                double ux = (b.getX() - a.getX()) / len, uy = (b.getY() - a.getY()) / len;
                int mask = 0;
                for (int k = 0; k < n; k++) {
                    double dx = pr.p(k).getX() - a.getX(), dy = pr.p(k).getY() - a.getY();
                    double along = dx * ux + dy * uy, perp = Math.abs(-dx * uy + dy * ux);
                    if (perp <= halfW && along >= -1 && along <= len + 1) {
                        mask |= 1 << k;
                    }
                }
                if (!seen.add(mask) || poisonNear(pr, a, b)) {
                    continue;
                }
                double heading = Math.atan2(uy, ux);
                addTraversal(pr, mask, i, j, heading);
                addTraversal(pr, mask, j, i, heading + Math.PI);
            }
        }
        return pr;
    }

    private static void addTraversal(Problem pr, int mask, int entry, int exit, double heading) {
        pr.tMask.add(mask);
        pr.tEntry.add(entry);
        pr.tExit.add(exit);
        pr.tHead.add(heading);
    }

    /** An opponent ball anywhere under the mouth on the a->b pass. */
    private static boolean poisonNear(Problem pr, Point a, Point b) {
        double half = CvV2Config.INTAKE_MOUTH_MM / 2 + DetectionModel.ballRadius();
        for (BallTracker.Track t : pr.poison) {
            if (distToSegment(t.mean(), a, b) <= half) {
                return true;
            }
        }
        return false;
    }

    // ---- solve ----

    /**
     * @param room   balls the intake can still take
     * @param budget seconds left, including the drive to the exit
     * @param exits  where the robot must go next (shoot point); empty = anywhere
     */
    public Plan plan(List<BallTracker.Track> tracks, Position robotPose, int room, double budget, List<Point> exits) {
        Point robot = robotPose.toPoint();
        Problem pr = build(tracks, robot);
        int n = pr.balls.size(), k = pr.k();
        if (n == 0 || room <= 0 || budget <= 0) {
            return EMPTY;
        }
        int states = 1 << n;
        double[][] t = new double[states][k];
        int[][] parent = new int[states][k];
        for (double[] row : t) {
            java.util.Arrays.fill(row, Double.POSITIVE_INFINITY);
        }
        // travel between ball exits and entries, computed once (path planner per pair)
        double[][] drive = new double[n][n];
        double[][] turn = new double[n][k];
        for (int a = 0; a < n; a++) {
            for (int b = 0; b < n; b++) {
                drive[a][b] = a == b ? 0 : driveS(pr.p(a), pr.p(b));
            }
            for (int kk = 0; kk < k; kk++) {
                turn[a][kk] = turnS(pr.p(a), pr.p(pr.tEntry.get(kk)), pr.tHead.get(kk));
            }
        }
        double[] pass = new double[k];
        for (int kk = 0; kk < k; kk++) {
            pass[kk] = pr.passS(kk);
            int m = pr.tMask.get(kk);
            if (Integer.bitCount(m) > room) {
                continue;
            }
            double s = pr.legS(robot, kk);
            if (s <= budget && s < t[m][kk]) {
                t[m][kk] = s;
                parent[m][kk] = -1;
            }
        }
        for (int mask = 1; mask < states; mask++) {
            for (int kk = 0; kk < k; kk++) {
                double base = t[mask][kk];
                if (base == Double.POSITIVE_INFINITY) {
                    continue;
                }
                int from = pr.tExit.get(kk);
                for (int k2 = 0; k2 < k; k2++) {
                    int add = pr.tMask.get(k2);
                    if ((add & ~mask) == 0) {
                        continue; // takes nothing new
                    }
                    int nm = mask | add;
                    if (Integer.bitCount(nm) > room) {
                        continue;
                    }
                    int entry = pr.tEntry.get(k2);
                    double s = base + drive[from][entry] + turn[from][k2] + pass[k2];
                    if (s <= budget && s < t[nm][k2]) {
                        t[nm][k2] = s;
                        parent[nm][k2] = mask * k + kk;
                    }
                }
            }
        }
        // best end state, scored with the drive to the exit
        double[] exitS = new double[n];
        for (int a = 0; a < n; a++) {
            exitS[a] = exitS(pr.p(a), exits);
        }
        int bestMask = -1, bestK = -1;
        double bestScore = 0;
        for (int mask = 1; mask < states; mask++) {
            double v = 0;
            for (int i = 0; i < n; i++) {
                if ((mask & (1 << i)) != 0) {
                    v += pr.value[i];
                }
            }
            for (int kk = 0; kk < k; kk++) {
                double e = exitS[pr.tExit.get(kk)];
                if (t[mask][kk] + e > budget) {
                    continue;
                }
                double s = scoreOf(v, t[mask][kk], e);
                if (s > bestScore) {
                    bestScore = s;
                    bestMask = mask;
                    bestK = kk;
                }
            }
        }
        if (bestMask < 0) {
            return EMPTY;
        }
        List<Integer> order = new ArrayList<>();
        int mask = bestMask, kk = bestK;
        double route = t[bestMask][bestK];
        while (true) {
            order.add(kk);
            int pp = parent[mask][kk];
            if (pp < 0) {
                break;
            }
            mask = pp / k;
            kk = pp % k;
        }
        Collections.reverse(order);
        List<Step> steps = new ArrayList<>();
        int taken = 0;
        double value = 0;
        for (int step : order) {
            int m = pr.tMask.get(step) & ~taken;
            taken |= pr.tMask.get(step);
            List<Integer> ids = new ArrayList<>();
            for (int i = 0; i < n; i++) {
                if ((m & (1 << i)) != 0) {
                    ids.add(pr.balls.get(i).id);
                    value += pr.value[i];
                }
            }
            int[] arr = new int[ids.size()];
            for (int i = 0; i < arr.length; i++) {
                arr[i] = ids.get(i);
            }
            int en = pr.tEntry.get(step), ex = pr.tExit.get(step);
            steps.add(new Step(arr, pr.balls.get(en).id, pr.balls.get(ex).id, pr.p(en), pr.p(ex), pr.tHead.get(step)));
        }
        return new Plan(steps, route, exitS[pr.tExit.get(bestK)], value, Integer.bitCount(bestMask));
    }

    /**
     * The same plan re-scored with the current tracks (for hysteresis): balls gone count 0, moved balls use their new mean.
     */
    public double rescore(Plan plan, List<BallTracker.Track> tracks, Position robotPose, List<Point> exits) {
        if (plan.isEmpty()) {
            return 0;
        }
        Point at = robotPose.toPoint();
        double time = 0, value = 0;
        Set<Integer> counted = new HashSet<>();
        for (Step s : plan.steps) {
            Point entry = meanOr(tracks, s.entryId, s.entry), exit = meanOr(tracks, s.exitId, s.exit);
            time += driveS(at, entry) + turnS(at, entry, s.headingRad)
                    + Point.distance(entry, exit) / CvV2Config.V_INTAKE_MM_S + CvV2Config.STOP_S;
            for (int id : s.ids) {
                BallTracker.Track t = find(tracks, id);
                if (t != null && t.isConfirmed() && counted.add(id)) {
                    value += t.r * points(t);
                }
            }
            at = exit;
        }
        return scoreOf(value, time, exitS(at, exits));
    }

    public static boolean shouldSwitch(double currentScore, double newScore) {
        return newScore > currentScore * (1 + CvV2Config.HYSTERESIS) + CvV2Config.HYSTERESIS_DELTA;
    }

    static double scoreOf(double value, double routeS, double exitS) {
        return value - CvV2Config.EPS_TIME * (routeS + (1 + CvV2Config.EXIT_WEIGHT) * exitS);
    }

    /** Expected points of a ball if it exists: E over the type posterior (nectar of ours 2, pollen 1, theirs 0). */
    double points(BallTracker.Track t) {
        return BallCluster.NECTAR_POINTS * t.typeProb(BallCluster.allianceType(alliance))
                + BallCluster.POLLEN_POINTS * t.typeProb(BallInformation.Type.YELLOW);
    }

    // ---- travel time ----

    /** Trapezoidal profile over the planner's path length (straight line when clear or no planner). */
    double driveS(Point a, Point b) {
        double len = pathMm(a, b);
        double v = CvV2Config.V_MAX_MM_S, acc = CvV2Config.A_MAX_MM_S2;
        return len > v * v / acc ? len / v + v / acc : 2 * Math.sqrt(len / acc);
    }

    /** Waypoints after a, ending at b (PathPlanning.plan), or null with no planner / no route. */
    List<Point> pathOrNull(Point a, Point b) {
        return paths == null ? null : paths.plan(a, b);
    }

    double pathMm(Point a, Point b) {
        List<Point> path = pathOrNull(a, b);
        if (path == null) {
            // ponytail: no route (a ball inside a flower buffer) is priced as a straight line; the drive then fails
            // and that node is forgotten, same as V1. Add an "unreachable" check if that wastes a pass.
            return Point.distance(a, b);
        }
        double len = 0;
        Point prev = a;
        for (Point p : path) {
            len += Point.distance(prev, p);
            prev = p;
        }
        return len;
    }

    /** Turning from the leg direction onto the swath line; either intake may lead, so mod pi. */
    static double turnS(Point from, Point entry, double headingRad) {
        if (Double.isNaN(headingRad) || Point.distance(from, entry) < 1) {
            return 0;
        }
        double leg = Math.atan2(entry.getY() - from.getY(), entry.getX() - from.getX());
        double d = Math.abs(Math.IEEEremainder(headingRad - leg, Math.PI));
        return d / CvV2Config.OMEGA_RAD_S;
    }

    double exitS(Point from, List<Point> exits) {
        if (exits == null || exits.isEmpty()) {
            return 0;
        }
        double best = Double.POSITIVE_INFINITY;
        for (Point e : exits) {
            best = Math.min(best, driveS(from, e));
        }
        return best;
    }

    private static BallTracker.Track find(List<BallTracker.Track> tracks, int id) {
        for (BallTracker.Track t : tracks) {
            if (t.id == id) {
                return t;
            }
        }
        return null;
    }

    private static Point meanOr(List<BallTracker.Track> tracks, int id, Point fallback) {
        BallTracker.Track t = find(tracks, id);
        return t == null ? fallback : t.mean();
    }

    static double distToSegment(Point p, Point a, Point b) {
        double dx = b.getX() - a.getX(), dy = b.getY() - a.getY();
        double len2 = dx * dx + dy * dy;
        double s = len2 == 0 ? 0 : ((p.getX() - a.getX()) * dx + (p.getY() - a.getY()) * dy) / len2;
        s = Math.max(0, Math.min(1, s));
        return Point.distance(p, new Point(a.getX() + s * dx, a.getY() + s * dy));
    }
}
