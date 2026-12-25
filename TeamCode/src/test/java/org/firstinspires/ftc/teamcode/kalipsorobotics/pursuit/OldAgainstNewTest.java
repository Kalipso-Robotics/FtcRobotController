package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.biobuzz.TwoTipSoloAuto;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.DriveConstants;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.HolonomicDrive;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.KalipsoFrame;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization.Localizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.time.FakeClock;
import org.junit.After;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Random;

/**
 * Throwaway: Cubelib's follower against the old pursuit classes, on the paths Kalipso drives.
 * Poses are {x mm, y mm, heading deg} in Kalipso's frame. Deleted together with the old classes.
 */
public class OldAgainstNewTest {
    private static final double DT = 0.02;
    private static final double[] START = {787, 3417.5, 180}, GARDEN = {240, 3378, 0}, GARDEN_SHOOT = {887, 3417.5, 0},
            A = {787, 3300, 90}, B = {1191, 487, 90}, BALLS = {309, 1272, 180}, PARK = {309.12, 1271.89, 180},
            CLEAR = {809, 1037, 90}, FLOWER_2 = {482, 2392, 0}, BEFORE_2 = {482, 2492, 0}, BEFORE_2_FROM_B = {609, 1072, 0},
            OUT_2 = {500, 2400, 0}, IN_2 = {182, 2392, 0}, FLOWER_1, BEFORE_1, IN_1;

    static {
        Position f = TwoTipSoloAuto.FLOWER_INTAKE_POSITION_1;
        FLOWER_1 = new double[]{f.getX(), f.getY(), Math.toDegrees(f.getTheta())};
        BEFORE_1 = new double[]{f.getX(), f.getY() + 100, FLOWER_1[2]};
        IN_1 = new double[]{f.getX(), f.getY() - 300, FLOWER_1[2]};
    }

    /** Every path of both autos: where the robot is when it starts, then the points. */
    private static final double[][][] AUTO_PATHS = {
            {START, GARDEN}, {GARDEN, GARDEN_SHOOT},
            {GARDEN_SHOOT, {573, 2983, 90}, {720, 1177, 90}, B},
            {GARDEN_SHOOT, B}, {GARDEN_SHOOT, A},
            {B, BEFORE_1, FLOWER_1}, {A, CLEAR, BEFORE_1, FLOWER_1},
            {IN_1, BALLS}, {IN_1, A}, {IN_1, B}, {IN_1, CLEAR, A},
            {BALLS, A}, {BALLS, B}, {BALLS, CLEAR, A},
            {A, BEFORE_2, FLOWER_2}, {B, BEFORE_2_FROM_B, FLOWER_2},
            {IN_2, OUT_2, A}, {IN_2, OUT_2, {437, 2060, 110}, B},
            {A, BALLS}, {B, BALLS}, {A, PARK}, {B, PARK}, {IN_2, PARK}, {GARDEN, PARK}, {START, PARK}};

    /** Not 1000: the lookahead would be exactly 6 samples there, and rounding would pick the sample aimed at. */
    private static final double LINE_MM = 1010;

    private double maxMm, maxDeg, maxSpeedMm, maxSpeedPercent, maxSeconds;
    private int splitDifferently, points, over;
    private String worstPath = "";

    @After
    public void restoreSpacing() {
        DriveConstants.SAMPLE_SPACING_MM = 25;
    }

    @Test
    public void bothAutosPathsAreTheSame() {
        for (double spacing : new double[]{25.4, 25}) {
            DriveConstants.SAMPLE_SPACING_MM = spacing;
            maxMm = maxDeg = maxSpeedMm = maxSpeedPercent = maxSeconds = points = over = 0;
            for (double[][] path : AUTO_PATHS) comparePaths(path);
            report("nominal starts, old spacing " + spacing + " mm");
            Random random = new Random(1);
            for (int k = 0; k < 40; k++) {
                for (double[][] path : AUTO_PATHS) {
                    double[][] moved = path.clone();
                    moved[0] = new double[]{path[0][0] + 40 * (2 * random.nextDouble() - 1),
                            path[0][1] + 40 * (2 * random.nextDouble() - 1), path[0][2] + 5 * (2 * random.nextDouble() - 1)};
                    comparePaths(moved);
                }
            }
            report("plus starts up to 40 mm and 5 deg off, old spacing " + spacing + " mm");
            assertEquals(0, splitDifferently);
            assertTrue(maxMm + " mm", maxMm < 1);
            assertTrue(maxSeconds + " s", maxSeconds < 0.005);
            // The rest are single samples next to a waypoint, where the heading rate or the speed jumps.
            assertTrue(over + " of " + points, over < 0.001 * points);
        }
    }

    /** The one place the split rule differs is a corner between 90 and 90.6 degrees. No auto corner is near it. */
    @Test
    public void noAutoCornerIsNearASquareCorner() {
        double nearest = 180;
        for (double[][] path : AUTO_PATHS) {
            for (int i = 1; i + 1 < path.length; i++) {
                double turn = Math.abs(Math.toDegrees(Math.IEEEremainder(
                        Math.atan2(path[i + 1][1] - path[i][1], path[i + 1][0] - path[i][0])
                                - Math.atan2(path[i][1] - path[i - 1][1], path[i][0] - path[i - 1][0]), 2 * Math.PI)));
                System.out.printf("corner of %.1f deg at %s%n", turn, Arrays.toString(path[i]));
                nearest = Math.min(nearest, Math.abs(turn - 90));
            }
        }
        System.out.printf("nearest corner is %.1f deg from square%n", nearest);
        assertTrue("" + nearest, nearest > 1);
    }

    private void comparePaths(double[][] waypoints) {
        List<List<org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.PathPoint>> old =
                org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.Path.fromWaypoints(
                        oldPoses(waypoints), DriveConstants.feedforward(), DriveConstants.kinematics()).legs();
        Kinematics kinematics = kinematics();
        List<List<PathPoint>> legs = Profile.legs(newPath(waypoints), DriveConstants.FOLLOWER,
                new DriveFeedforward(DriveConstants.FOLLOWER, kinematics));
        if (old.size() != legs.size()) {
            splitDifferently++;
            System.out.println("split differently: " + old.size() + " against " + legs.size() + " legs " + Arrays.deepToString(waypoints));
            return;
        }
        for (int leg = 0; leg < legs.size(); leg++) {
            List<double[]> a = new ArrayList<>();
            for (org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.PathPoint p : old.get(leg)) {
                a.add(new double[]{p.distance, p.pose.x, p.pose.y, p.pose.heading, p.speed});
            }
            List<double[]> b = new ArrayList<>();
            for (PathPoint p : legs.get(leg)) {
                Position pose = KalipsoFrame.toKalipso(p.pose);
                b.add(new double[]{(p.distance - legs.get(leg).get(0).distance) * 25.4, pose.getX(), pose.getY(), pose.getTheta(), p.speed * 25.4});
            }
            double lengthA = a.get(a.size() - 1)[0], lengthB = b.get(b.size() - 1)[0];
            assertEquals(lengthA, lengthB, 1);
            maxSeconds = Math.max(maxSeconds, Math.abs(seconds(a) - seconds(b)));
            for (int i = 0; i <= 400; i++) {
                double[] pa = at(a, lengthA * i / 400), pb = at(b, lengthB * i / 400);
                double degrees = Math.abs(Math.toDegrees(wrap(pa[3] - pb[3])));
                double percent = pa[4] > 150 ? 100 * Math.abs(pa[4] - pb[4]) / pa[4] : 0;
                points++;
                if (degrees > 0.5 || percent > 3) over++;
                if (degrees > maxDeg) worstPath = String.format("%.0f of %.0f mm on %s", lengthA * i / 400, lengthA, Arrays.deepToString(waypoints));
                maxMm = Math.max(maxMm, Math.hypot(pa[1] - pb[1], pa[2] - pb[2]));
                maxDeg = Math.max(maxDeg, degrees);
                maxSpeedMm = Math.max(maxSpeedMm, Math.abs(pa[4] - pb[4]));
                maxSpeedPercent = Math.max(maxSpeedPercent, percent);
            }
        }
    }

    private void report(String what) {
        System.out.printf("PATHS %s: %.3f mm, %.3f deg, speed %.2f %% above 150 mm/s (%.1f mm/s), planned time %.4f s, "
                        + "%.2f %% of points over 0.5 deg or 3 %%, %d split differently, worst heading %s%n",
                what, maxMm, maxDeg, maxSpeedPercent, maxSpeedMm, maxSeconds, 100.0 * over / points, splitDifferently, worstPath);
    }

    /** Planned time of a leg, leaving out the last 100 mm where the planned speed goes to 0. */
    private static double seconds(List<double[]> leg) {
        double seconds = 0, length = leg.get(leg.size() - 1)[0];
        for (double d = 0; d < length - 100; d++) seconds += 1 / at(leg, d)[4];
        return seconds;
    }

    private static double[] at(List<double[]> samples, double distance) {
        int i = 1;
        while (i < samples.size() - 1 && samples.get(i)[0] < distance) i++;
        if (samples.size() == 1) return samples.get(0);
        double[] a = samples.get(i - 1), b = samples.get(i);
        double t = (distance - a[0]) / (b[0] - a[0]);
        double[] out = new double[a.length];
        for (int k = 0; k < out.length; k++) out[k] = a[k] + (b[k] - a[k]) * t;
        out[3] = a[3] + wrap(b[3] - a[3]) * t;
        return out;
    }

    @Test
    public void wheelPowersMatchInEveryDirection() {
        DriveConstants.SAMPLE_SPACING_MM = 25.4;
        double worst = 0;
        int runs = 0, loops = 0, otherWay = 0;
        for (double heading = -180; heading <= 180; heading += 45) {
            for (double travel = 0; travel < 360; travel += 30) {
                for (double turn : new double[]{-180, -179, -90, 0, 45, 179, 180}) {
                    double c = Math.cos(Math.toRadians(travel)), s = Math.sin(Math.toRadians(travel));
                    Drives drives = new Drives(new double[][]{
                            {1500, 1500, heading}, {1500 + LINE_MM * c, 1500 + LINE_MM * s, heading + turn}});
                    drives.runTogether();
                    assertTrue(turn == 0 || drives.newTurn * turn > 0);
                    if (drives.oldTurn * drives.newTurn < 0) {
                        assertEquals(180, Math.abs(turn), 0);
                        otherWay++;
                        continue;
                    }
                    if (drives.worst > 1e-6) System.out.printf("differs: heading %.0f travel %.0f turn %.0f by %.5f%n", heading, travel, turn, drives.worst);
                    worst = Math.max(worst, drives.worst);
                    loops += drives.count / 4;
                    runs++;
                    assertEquals(drives.oldArrived, drives.newArrived);
                }
            }
        }
        System.out.printf("POWERS straight lines, equal spacing, %d runs, %d loops: worst %.8f. "
                + "The old code turned against the requested direction in %d more%n", runs, loops, worst, otherWay);
        assertTrue("" + worst, worst < 1e-6);
    }

    @Test
    public void wheelPowersMatchTurningInPlaceBothWays() {
        double worst = 0;
        int runs = 0, otherWay = 0;
        for (double heading = -180; heading <= 180; heading += 15) {
            for (double turn : new double[]{180, -180, 179.99, -179.99, 90, -90, 5.1, -5.1}) {
                Drives drives = new Drives(new double[][]{{1500, 1500, heading}, {1500, 1500, heading + turn}});
                drives.runTogether();
                assertTrue(drives.newTurn * turn > 0);
                assertEquals(drives.oldArrived, drives.newArrived);
                if (drives.oldTurn * drives.newTurn < 0) {
                    assertEquals(180, Math.abs(turn), 0);
                    otherWay++;
                    continue;
                }
                worst = Math.max(worst, drives.worst);
                runs++;
            }
        }
        System.out.printf("POWERS turns in place, %d runs: worst %.8f. "
                + "The old code turned against the requested direction in %d more%n", runs, worst, otherWay);
        assertTrue("" + worst, worst < 1e-6);
    }

    @Test
    public void bothAutosDriveTheSame() {
        for (double spacing : new double[]{25.4, 25}) {
            DriveConstants.SAMPLE_SPACING_MM = spacing;
            double worst = 0, sum = 0, apart = 0, offPath = 0, seconds = 0, settled = 0;
            long count = 0;
            int identical = 0;
            for (double[][] path : AUTO_PATHS) {
                Drives drives = new Drives(path);
                drives.runTogether();
                worst = Math.max(worst, drives.worst);
                sum += drives.sum;
                count += drives.count;
                if (drives.worst < 1e-3) identical++;

                List<double[]> old = new Drives(path).runAlone(true);
                List<double[]> now = new Drives(path).runAlone(false);
                double thisOff = 0, thisApart = 0;
                for (int i = 0; i < Math.min(old.size(), now.size()); i++) {
                    thisApart = Math.max(thisApart, distance(old.get(i), now.get(i)));
                    thisOff = Math.max(thisOff, offTrack(now.get(i), old));
                }
                apart = Math.max(apart, thisApart);
                offPath = Math.max(offPath, thisOff);
                seconds = Math.max(seconds, DT * Math.abs(old.size() - now.size()));
                settled = Math.max(settled, distance(old.get(old.size() - 1), now.get(now.size() - 1)));
                System.out.printf("%s: powers worst %.4f, average %.5f; alone %.1f mm apart, %.1f mm off the old track, %.2f and %.2f s%n",
                        Arrays.deepToString(path), drives.worst, drives.sum / drives.count, thisApart, thisOff, DT * old.size(), DT * now.size());
            }
            System.out.printf("AUTOS old spacing %.1f mm: %d of %d paths have equal powers, worst %.4f, average %.5f. "
                            + "Each alone: %.1f mm apart in time, %.1f mm off the other's track, %.1f mm at the end, %.2f s%n",
                    spacing, identical, AUTO_PATHS.length, worst, sum / count, apart, offPath, settled, seconds);
            assertTrue("" + offPath, offPath < 10);
            assertTrue("" + seconds, seconds < 0.05);
        }
    }

    private static double distance(double[] a, double[] b) {
        return Math.hypot(a[0] - b[0], a[1] - b[1]);
    }

    private static double offTrack(double[] p, List<double[]> track) {
        double nearest = distance(p, track.get(0));
        for (int i = 1; i < track.size(); i++) {
            double[] a = track.get(i - 1), b = track.get(i);
            double length = distance(a, b);
            double t = length == 0 ? 0 : ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / (length * length);
            t = Math.max(0, Math.min(1, t));
            nearest = Math.min(nearest, distance(p, new double[]{a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t}));
        }
        return nearest;
    }

    /** One simulated robot, in Kalipso's frame, that either follower can drive. */
    private static final class Drives {
        private final double[] pose;
        private final double[] rim = new double[3]; // forward, right, clockwise at the wheel rim, mm/s
        private double[] oldPowers = new double[4];
        private double[] newPowers = new double[4];
        private final FakeClock clock = new FakeClock();
        private final HolonomicDrive old;
        private final Follower now;
        double worst, sum;
        long count;
        int oldArrived = -1, newArrived = -1;
        /** Clockwise power on the first loops, to see which way each follower turns. */
        double oldTurn, newTurn;

        Drives(double[][] points) {
            pose = new double[]{points[0][0], points[0][1], Math.toRadians(points[0][2])};
            old = new HolonomicDrive(
                    new org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.Localizer() {
                        @Override public org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.Pose2d pose() {
                            return new org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.Pose2d(pose[0], pose[1], pose[2]);
                        }
                        @Override public org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.ChassisSpeeds fieldVelocity() {
                            double[] v = velocity();
                            return new org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.ChassisSpeeds(v[0], v[1], v[2]);
                        }
                    }, DriveConstants.kinematics(), DriveConstants.feedforward(), new HolonomicDrive.Motors() {
                        @Override public double batteryVolts() { return 12; }
                        @Override public void setPower(double fl, double fr, double bl, double br) {
                            oldPowers = new double[]{fl, fr, bl, br};
                        }
                    });
            now = new Follower(new Localizer() {
                @Override public void update() {}
                @Override public Pose2d pose() { return KalipsoFrame.toPedro(pose[0], pose[1], pose[2]); }
                @Override public ChassisSpeeds fieldVelocity() {
                    double[] v = velocity();
                    return KalipsoFrame.velocityToPedro(v[0], v[1], v[2]);
                }
                @Override public void setPose(Pose2d pose) {}
            }, new Drivetrain() {
                @Override public Kinematics kinematics() { return OldAgainstNewTest.kinematics(); }
                @Override public double batteryVolts() { return 12; }
                @Override public void setPowers(double[] wheels) { newPowers = wheels.clone(); }
            }, DriveConstants.FOLLOWER, clock);
            old.follow(oldPoses(points), false);
            now.follow(newPath(points));
        }

        /** Both see the same pose and velocity every loop. The old powers move the robot. */
        void runTogether() {
            for (int i = 1; i < 500 && (oldArrived < 0 || newArrived < 0); i++) {
                clock.advanceMillis(DT * 1000);
                if (oldArrived < 0) old.periodic(DT);
                now.periodic();
                if (oldArrived < 0 && old.atGoal()) oldArrived = i;
                if (newArrived < 0 && now.status() == Follower.Status.ARRIVED) newArrived = i;
                if (i == 1) {
                    oldTurn = clockwise(oldPowers);
                    newTurn = clockwise(newPowers);
                }
                if (oldArrived < 0 && newArrived < 0) {
                    for (int w = 0; w < 4; w++) {
                        double difference = Math.abs(oldPowers[w] - newPowers[w]);
                        worst = Math.max(worst, difference);
                        sum += difference;
                        count++;
                    }
                }
                move(oldPowers);
            }
        }

        private static double clockwise(double[] p) {
            return Math.rint(1e6 * (p[0] - p[1] + p[2] - p[3]));
        }

        List<double[]> runAlone(boolean withOld) {
            List<double[]> track = new ArrayList<>();
            while (track.size() < 500 && !(withOld ? old.atGoal() : now.isFinished())) {
                clock.advanceMillis(DT * 1000);
                if (withOld) old.periodic(DT); else now.periodic();
                move(withOld ? oldPowers : newPowers);
                track.add(pose.clone());
            }
            return track;
        }

        private double[] velocity() {
            double c = Math.cos(pose[2]), s = Math.sin(pose[2]);
            return new double[]{c * rim[0] - s * rim[1], s * rim[0] + c * rim[1], rim[2] / LEVER_MM};
        }

        /** Strafe and turn need more volts than forward, as on a real robot, so the velocity feedback has work to do. */
        private void move(double[] p) {
            double[] volts = {3 * (p[0] + p[1] + p[2] + p[3]), 3 * (p[0] - p[1] - p[2] + p[3]), 3 * (p[0] - p[1] + p[2] - p[3])};
            double[] kS = {1.76, 2.2, 1.9}, kV = {0.00434, 0.0053, 0.0046};
            for (int step = 0; step < 20; step++) {
                for (int i = 0; i < 3; i++) {
                    double drag = rim[i] == 0 ? Math.max(-kS[i], Math.min(kS[i], volts[i])) : kS[i] * Math.signum(rim[i]);
                    double before = rim[i];
                    rim[i] += (volts[i] - drag - kV[i] * rim[i]) / 0.001 * DT / 20;
                    if (before * rim[i] < 0 && Math.abs(volts[i]) <= kS[i]) rim[i] = 0;
                }
                double[] v = velocity();
                for (int i = 0; i < 3; i++) pose[i] += v[i] * DT / 20;
            }
        }
    }

    private static final double LEVER_MM = (DriveConstants.DRIVE.wheelbase + DriveConstants.DRIVE.trackWidth) / 2 * 25.4;

    private static Kinematics kinematics() {
        return new MecanumKinematics(DriveConstants.DRIVE.wheelbase, DriveConstants.DRIVE.trackWidth);
    }

    private static List<org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.Pose2d> oldPoses(double[][] points) {
        List<org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.Pose2d> poses = new ArrayList<>();
        for (double[] p : points) {
            poses.add(new org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.Pose2d(p[0], p[1], Math.toRadians(p[2])));
        }
        return poses;
    }

    private static Path newPath(double[][] points) {
        Pose2d[] poses = new Pose2d[points.length];
        for (int i = 0; i < poses.length; i++) poses[i] = KalipsoFrame.toPedro(points[i][0], points[i][1], Math.toRadians(points[i][2]));
        return Path.from(poses[0]).waypoints(DriveConstants.FOLLOWER.lookahead, Arrays.copyOfRange(poses, 1, poses.length));
    }

    private static double wrap(double angle) {
        return Math.IEEEremainder(angle, 2 * Math.PI);
    }
}
