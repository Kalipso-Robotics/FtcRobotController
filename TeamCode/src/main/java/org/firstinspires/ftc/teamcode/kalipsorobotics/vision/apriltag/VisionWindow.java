package org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;

import java.util.Arrays;

/**
 * The last 64 tag samples taken while the robot AND turret were still, as a ring of primitive arrays (nothing allocated
 * per sample). median() turns the fresh ones into one pose in two passes (research R4b):
 *   heading = median of the samples' chain headings (a flipped tag does not move it);
 *   x, y    = median of (tag on the field - tag in the robot frame turned by that median heading),
 * because x/y from p carries the PnP rotation error times the range. The single-pass p-based x/y comes back as poseP.
 * Not thread-safe: one vision thread offers and reads.
 */
public final class VisionWindow {
    private static final int SLOTS = 64;

    private final double[] theta = new double[SLOTS];
    private final double[] tagFieldX = new double[SLOTS], tagFieldY = new double[SLOTS];
    private final double[] tagInRobotX = new double[SLOTS], tagInRobotY = new double[SLOTS];
    private final double[] xp = new double[SLOTS], yp = new double[SLOTS];
    private final long[] nanos = new long[SLOTS];
    private int count = 0;
    private int next = 0;

    // Scratch for median(): reused, so no per-call arrays.
    private final int[] fresh = new int[SLOTS];
    private final double[] work = new double[SLOTS];
    private final double[] sx = new double[SLOTS], sy = new double[SLOTS];

    /** The robot moved: nothing before now counts. Otherwise add the sample, but only if the turret is still too. */
    public void offer(TagFix fix, long frameNanos, boolean robotStill, boolean turretStill) {
        if (!robotStill) {
            clear();
            return;
        }
        if (!turretStill || fix.robotInField == null || fix.tagFieldXY == null) return;
        theta[next] = fix.robotInField.getTheta();
        tagFieldX[next] = fix.tagFieldXY[0];
        tagFieldY[next] = fix.tagFieldXY[1];
        tagInRobotX[next] = fix.tagInRobotXY[0];
        tagInRobotY[next] = fix.tagInRobotXY[1];
        xp[next] = fix.robotInField.getX();
        yp[next] = fix.robotInField.getY();
        nanos[next] = frameNanos;
        next = (next + 1) % SLOTS;
        count = Math.min(count + 1, SLOTS);
    }

    public void clear() {
        count = 0;
        next = 0;
    }

    /** The pose from the samples at most REZERO_WINDOW_MS old; samples == 0 (and null poses) when there are none. */
    public VisionPose median(long nowNanos) {
        return median(nowNanos, Double.NaN);
    }

    /** As median(nowNanos), plus poseOdoHeading: the x/y medians worked out with odometryTheta (NaN = leave it null). */
    public VisionPose median(long nowNanos, double odometryTheta) {
        long windowNanos = (long) (AprilTagConfig.REZERO_WINDOW_MS * 1e6);
        int n = 0;
        int newest = -1;
        for (int i = 0; i < count; i++) {
            if (nowNanos - nanos[i] > windowNanos) continue;
            fresh[n++] = i;
            if (newest < 0 || nanos[i] > nanos[newest]) newest = i;
        }
        if (n == 0) return new VisionPose(null, null, 0, 0, 0);

        // Heading: median of the wrapped differences to the newest, added back (so +-180 does not split it).
        double ref = theta[newest];
        for (int k = 0; k < n; k++) work[k] = MathFunctions.angleWrapRad(theta[fresh[k]] - ref);
        double thetaMed = MathFunctions.angleWrapRad(ref + median(work, n));

        // x/y: second pass with that heading. Also the single-pass p-based medians.
        double cos = Math.cos(thetaMed), sin = Math.sin(thetaMed);
        for (int k = 0; k < n; k++) {
            int i = fresh[k];
            sx[k] = tagFieldX[i] - (tagInRobotX[i] * cos - tagInRobotY[i] * sin);
            sy[k] = tagFieldY[i] - (tagInRobotX[i] * sin + tagInRobotY[i] * cos);
        }
        System.arraycopy(sx, 0, work, 0, n);
        double x = median(work, n);
        System.arraycopy(sy, 0, work, 0, n);
        double y = median(work, n);
        for (int k = 0; k < n; k++) work[k] = xp[fresh[k]];
        double px = median(work, n);
        for (int k = 0; k < n; k++) work[k] = yp[fresh[k]];
        double py = median(work, n);

        double spreadMm = 0, spreadDeg = 0;
        for (int k = 0; k < n; k++) {
            spreadMm = Math.max(spreadMm, Math.hypot(sx[k] - x, sy[k] - y));
            spreadDeg = Math.max(spreadDeg, Math.abs(Math.toDegrees(MathFunctions.angleWrapRad(theta[fresh[k]] - thetaMed))));
        }
        // x/y again with odometry's heading: what gets written when the vision heading is not applied.
        Position poseOdoHeading = null;
        if (!Double.isNaN(odometryTheta)) {
            double oc = Math.cos(odometryTheta), os = Math.sin(odometryTheta);
            for (int k = 0; k < n; k++) {
                int i = fresh[k];
                work[k] = tagFieldX[i] - (tagInRobotX[i] * oc - tagInRobotY[i] * os);
            }
            double ox = median(work, n);
            for (int k = 0; k < n; k++) {
                int i = fresh[k];
                work[k] = tagFieldY[i] - (tagInRobotX[i] * os + tagInRobotY[i] * oc);
            }
            double oy = median(work, n);
            poseOdoHeading = new Position(ox, oy, odometryTheta);
        }
        return new VisionPose(new Position(x, y, thetaMed), new Position(px, py, thetaMed), poseOdoHeading, n, spreadMm, spreadDeg);
    }

    /** Median of the first n values (sorts them in place); the mean of the middle two when n is even. */
    private static double median(double[] v, int n) {
        Arrays.sort(v, 0, n);
        return n % 2 == 1 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2;
    }
}
