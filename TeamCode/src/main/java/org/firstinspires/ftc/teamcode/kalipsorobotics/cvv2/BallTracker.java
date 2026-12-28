package org.firstinspires.ftc.teamcode.kalipsorobotics.cvv2;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.RobotFootprint;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.BallInformation;

import java.util.ArrayList;
import java.util.Collection;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Working memory: a multi-Bernoulli tracker over static balls (parallel to V1's sim/BallMemory, which stays).
 *
 * Each Track has existence r, Gaussian position (mean, P) and a Dirichlet type posterior. Per frame:
 *   predict  P += Q dt, r *= exp(-dt / TAU)
 *   associate  Hungarian on cost = nu' S^-1 nu + ln|S| - w ln p(type), gated at chi^2_2(0.99)
 *   update   Delta = pD (1 - g(z)/kappa), r' = r (1 - Delta) / (1 - r Delta)
 *            miss: g = 0, so r' = r (1 - pD) / (1 - r pD): looked and not seen lowers r, not looking (pD = 0) does nothing
 *            hit: Kalman update of the mean and P, Dirichlet count += confidence
 *   birth    unassociated detection outside every gate -> new track, r = R_BIRTH_PER_CONF * conf
 *   prune    r < R_PRUNE
 */
public class BallTracker {
    public static final String TAG = "CvV2";
    private static final BallInformation.Type[] TYPES = {
            BallInformation.Type.YELLOW, BallInformation.Type.RED, BallInformation.Type.BLUE};

    public static final class Track {
        public final int id;
        public double r;
        public double x, y;
        public double pxx, pxy, pyy;
        final double[] alpha = new double[3];
        boolean confirmed;

        Track(int id, double r, double x, double y, double[] cov) {
            this.id = id;
            this.r = r;
            this.x = x;
            this.y = y;
            pxx = cov[0];
            pxy = cov[1];
            pyy = cov[2];
            for (int i = 0; i < 3; i++) {
                alpha[i] = CvV2Config.TYPE_PRIOR;
            }
        }

        public Point mean() {
            return new Point(x, y);
        }

        public double typeProb(BallInformation.Type type) {
            int i = typeIndex(type);
            if (i < 0) {
                return 0;
            }
            return alpha[i] / (alpha[0] + alpha[1] + alpha[2]);
        }

        /** Most likely type. */
        public BallInformation.Type type() {
            int best = 0;
            for (int i = 1; i < 3; i++) {
                if (alpha[i] > alpha[best]) {
                    best = i;
                }
            }
            return TYPES[best];
        }

        public boolean isConfirmed() {
            return r > CvV2Config.R_CONFIRM;
        }

        /** RMS position sigma, mm (for logs). */
        public double sigmaMM() {
            return Math.sqrt((pxx + pyy) / 2);
        }

        @Override
        public String toString() {
            return String.format(Locale.US, "#%d %s (%.0f,%.0f) s=%.0f r=%.2f", id, type(), x, y, sigmaMM(), r);
        }
    }

    private final List<Track> tracks = new ArrayList<>();
    private int nextId = 1;
    private long lastFrameMs = 0;
    private long lastUpdateMs = -1;
    private int confirmedVersion = 0;

    /**
     * Reads SharedData; runs one update if V1's Raytracer published a new frame. True when it did.
     * ponytail: SharedData has the publish time, not the capture time; pose is looked up at publish time
     * (one frame latency, ~30-60 ms). Expose Raytracer's captureNanos if that shows up as smear.
     */
    public boolean poll() {
        long frameMs = SharedData.getBallInformationTimeMs();
        if (frameMs == 0 || frameMs == lastFrameMs) {
            return false;
        }
        lastFrameMs = frameMs;
        long ageNanos = (System.currentTimeMillis() - frameMs) * 1_000_000L;
        Position pose = SharedData.getOdometryWheelIMUPositionAt(System.nanoTime() - ageNanos);
        if (pose == null) {
            pose = SharedData.getOdometryWheelIMUPosition();
        }
        double omega = SharedData.getOdometryWheelIMUVelocity().getTheta(); // ponytail: assumed rad/s
        update(SharedData.getBallInformation(), pose, omega, frameMs);
        return true;
    }

    /** One frame: detections z (field mm) taken at pose. Pure, no SharedData. */
    public void update(List<BallInformation> z, Position pose, double omegaRadS, long frameMs) {
        double dt = lastUpdateMs < 0 ? 0 : Math.max(0, (frameMs - lastUpdateMs) / 1000.0);
        lastUpdateMs = frameMs;
        predict(dt);

        List<BallInformation> meas = new ArrayList<>();
        for (BallInformation b : z) {
            if (b != null) {
                meas.add(b);
            }
        }
        int n = tracks.size(), m = meas.size();
        double[][] cov = new double[m][];
        for (int j = 0; j < m; j++) {
            cov[j] = DetectionModel.R(meas.get(j).x, meas.get(j).y, pose);
        }
        double[][] cost = new double[n][m];
        for (int i = 0; i < n; i++) {
            for (int j = 0; j < m; j++) {
                cost[i][j] = cost(tracks.get(i), meas.get(j), cov[j]);
            }
        }
        int[] assign = Hungarian.solve(cost);
        boolean[] used = new boolean[m];
        double kappa = CvV2Config.CLUTTER_PER_FRAME / CvV2Config.CLUTTER_AREA_MM2;

        for (int i = 0; i < n; i++) {
            Track t = tracks.get(i);
            double pd = DetectionModel.pD(t.x, t.y, pose, omegaRadS);
            int j = assign[i];
            if (j < 0) {
                existence(t, pd);
                continue;
            }
            used[j] = true;
            BallInformation b = meas.get(j);
            double sxx = t.pxx + cov[j][0], sxy = t.pxy + cov[j][1], syy = t.pyy + cov[j][2];
            double det = sxx * syy - sxy * sxy;
            double nx = b.x - t.x, ny = b.y - t.y;
            double maha = (syy * nx * nx - 2 * sxy * nx * ny + sxx * ny * ny) / det;
            double g = Math.exp(-maha / 2) / (2 * Math.PI * Math.sqrt(det));
            existence(t, Math.max(pd, CvV2Config.PD_FLOOR_ON_HIT) * (1 - g / kappa));
            // Kalman: K = P S^-1, mean += K nu, P = (I - K) P
            double ixx = syy / det, ixy = -sxy / det, iyy = sxx / det;
            double kxx = t.pxx * ixx + t.pxy * ixy, kxy = t.pxx * ixy + t.pxy * iyy;
            double kyx = t.pxy * ixx + t.pyy * ixy, kyy = t.pxy * ixy + t.pyy * iyy;
            t.x += kxx * nx + kxy * ny;
            t.y += kyx * nx + kyy * ny;
            double pxx = (1 - kxx) * t.pxx - kxy * t.pxy;
            double pxy = (1 - kxx) * t.pxy - kxy * t.pyy;
            double pyy = -kyx * t.pxy + (1 - kyy) * t.pyy;
            t.pxx = pxx;
            t.pxy = pxy;
            t.pyy = pyy;
            int ti = typeIndex(b.type);
            if (ti >= 0) {
                t.alpha[ti] += b.confidence;
            }
        }

        for (int j = 0; j < m; j++) {
            if (used[j] || insideAnyGate(meas.get(j), cov[j])) {
                continue; // inside a gate but lost the assignment: a duplicate of a track, not a new ball
            }
            BallInformation b = meas.get(j);
            Track t = new Track(nextId++, Math.min(0.95, CvV2Config.R_BIRTH_PER_CONF * b.confidence), b.x, b.y, cov[j]);
            int ti = typeIndex(b.type);
            if (ti >= 0) {
                t.alpha[ti] += b.confidence;
            }
            tracks.add(t);
        }
        pruneAndCount();
        KLog.d(TAG, () -> "event=frame z=" + m + " tracks=" + tracks);
    }

    /** Tracks under the intake mouth at pose (leading end back or front): taken in or driven over. Removes them. */
    public List<Track> removeInIntake(Position pose, boolean back) {
        double half = (CvV2Config.INTAKE_MOUTH_MM) / 2;
        double tip = back ? RobotFootprint.BACK_MM : RobotFootprint.FRONT_MM;
        double ct = Math.cos(pose.getTheta()), st = Math.sin(pose.getTheta());
        List<Track> taken = new ArrayList<>();
        for (Track t : tracks) {
            double dx = t.x - pose.getX(), dy = t.y - pose.getY();
            double fwd = ct * dx + st * dy, right = -st * dx + ct * dy;
            double along = back ? -fwd : fwd;
            if (Math.abs(right) <= half && along <= tip + RobotFootprint.BALL_RADIUS_MM
                    && along >= tip - CvV2Config.INTAKE_MOUTH_DEPTH_MM) {
                taken.add(t);
            }
        }
        if (!taken.isEmpty()) {
            tracks.removeAll(taken);
            confirmedVersion++;
            KLog.d(TAG, () -> "event=intakeTook tracks=" + taken);
        }
        return taken;
    }

    /** Forget these tracks (planner could not reach them, like V1's forgetNear). */
    public void remove(Collection<Integer> ids) {
        boolean changed = false;
        for (int i = tracks.size() - 1; i >= 0; i--) {
            if (ids.contains(tracks.get(i).id)) {
                changed |= tracks.get(i).confirmed;
                tracks.remove(i);
            }
        }
        if (changed) {
            confirmedVersion++;
        }
    }

    public List<Track> getTracks() {
        return Collections.unmodifiableList(tracks);
    }

    public Track get(int id) {
        for (Track t : tracks) {
            if (t.id == id) {
                return t;
            }
        }
        return null;
    }

    /** Changes whenever a track crosses R_CONFIRM, or a confirmed one is removed: a replan trigger. */
    public int getConfirmedVersion() {
        return confirmedVersion;
    }

    /** Test/sim hook: add a track directly. */
    Track add(double r, double x, double y, double sigmaMM, BallInformation.Type type) {
        Track t = new Track(nextId++, r, x, y, new double[]{sigmaMM * sigmaMM, 0, sigmaMM * sigmaMM});
        int ti = typeIndex(type);
        if (ti >= 0) {
            t.alpha[ti] += 1;
        }
        t.confirmed = t.isConfirmed();
        tracks.add(t);
        return t;
    }

    private void predict(double dt) {
        if (dt <= 0) {
            return;
        }
        double survive = Math.exp(-dt / CvV2Config.TAU_SURVIVE_S);
        for (Track t : tracks) {
            t.pxx += CvV2Config.Q_MM2_PER_S * dt;
            t.pyy += CvV2Config.Q_MM2_PER_S * dt;
            t.r *= survive;
        }
    }

    /** The one Bernoulli update; delta = pD for a miss, pD (1 - g/kappa) for a hit. */
    static double existenceUpdate(double r, double delta) {
        return r * (1 - delta) / (1 - r * delta);
    }

    private static void existence(Track t, double delta) {
        t.r = Math.min(0.999, existenceUpdate(t.r, delta));
    }

    private double cost(Track t, BallInformation b, double[] cov) {
        double sxx = t.pxx + cov[0], sxy = t.pxy + cov[1], syy = t.pyy + cov[2];
        double det = sxx * syy - sxy * sxy;
        double nx = b.x - t.x, ny = b.y - t.y;
        double maha = (syy * nx * nx - 2 * sxy * nx * ny + sxx * ny * ny) / det;
        if (maha > CvV2Config.GATE_CHI2) {
            return Hungarian.FORBIDDEN;
        }
        double typeCost = typeIndex(b.type) < 0 ? 0 : -Math.log(t.typeProb(b.type));
        return maha + Math.log(det) + CvV2Config.TYPE_MISMATCH_WEIGHT * typeCost;
    }

    private boolean insideAnyGate(BallInformation b, double[] cov) {
        for (Track t : tracks) {
            if (cost(t, b, cov) < Hungarian.FORBIDDEN) {
                return true;
            }
        }
        return false;
    }

    private void pruneAndCount() {
        for (int i = tracks.size() - 1; i >= 0; i--) {
            Track t = tracks.get(i);
            if (t.r < CvV2Config.R_PRUNE) {
                if (t.confirmed) {
                    confirmedVersion++;
                }
                tracks.remove(i);
            } else if (t.isConfirmed() != t.confirmed) {
                t.confirmed = t.isConfirmed();
                confirmedVersion++;
            }
        }
    }

    static int typeIndex(BallInformation.Type type) {
        switch (type) {
            case YELLOW:
                return 0;
            case RED:
                return 1;
            case BLUE:
                return 2;
            default:
                return -1;
        }
    }
}
