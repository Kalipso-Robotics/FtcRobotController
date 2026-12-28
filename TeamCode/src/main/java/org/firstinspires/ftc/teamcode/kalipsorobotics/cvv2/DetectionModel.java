package org.firstinspires.ftc.teamcode.kalipsorobotics.cvv2;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.VisionConfig;

/**
 * What the camera can see and how well, from VisionConfig.ARDUCAM (read only).
 *
 * R(z): measurement covariance. Ground depth from pitch d = h / tan(theta), so dd/dtheta = (h^2 + d^2) / h:
 * range error grows ~d^2 and points away from the camera; bearing error grows ~d sideways.
 * R = Rot(phi) diag(s_range^2, s_bearing^2) Rot(phi)^T.
 *
 * pD(x): detection probability. The inverse of the Raytracer ray (field -> robot -> camera -> pixel),
 * times edge taper, range falloff, motion blur, and a line-of-sight check against the Hive legs and flowers.
 * 0 outside the frustum, so "not looking" never removes a ball.
 */
public final class DetectionModel {
    private DetectionModel() {
    }

    /** Covariance {xx, xy, yy} (mm^2) of a detection at z, seen from robot pose. */
    public static double[] R(double zx, double zy, Position pose) {
        VisionConfig.Mount m = VisionConfig.ARDUCAM.mount;
        Point cam = cameraPoint(pose);
        double dx = zx - cam.getX(), dy = zy - cam.getY();
        double d = Math.hypot(dx, dy);
        double h = Math.max(1, m.yMM - ballRadius());
        double sRange = CvV2Config.SIGMA_PITCH_RAD * (h * h + d * d) / h + CvV2Config.SIGMA_FLOOR_MM;
        double sBearing = CvV2Config.SIGMA_BEARING_RAD * d + CvV2Config.SIGMA_FLOOR_MM;
        double phi = Math.atan2(dy, dx), c = Math.cos(phi), s = Math.sin(phi);
        double a = sRange * sRange, b = sBearing * sBearing;
        return new double[]{a * c * c + b * s * s, (a - b) * c * s, a * s * s + b * c * c};
    }

    /** Probability the detector reports a ball at (x, y) in a frame taken at pose, robot turning at omega rad/s. */
    public static double pD(double x, double y, Position pose, double omegaRadS) {
        double[] px = project(x, y, pose);
        if (px == null) {
            return 0;
        }
        VisionConfig.Camera cam = VisionConfig.ARDUCAM;
        double u = px[0], v = px[1];
        double edge = Math.min(Math.min(u, cam.width - u), Math.min(v, cam.height - v));
        if (edge <= 0) {
            return 0;
        }
        double taper = Math.min(1, edge / CvV2Config.EDGE_TAPER_PX);
        Point c = cameraPoint(pose);
        double d = Math.hypot(x - c.getX(), y - c.getY());
        double range = d <= CvV2Config.RANGE_FULL_MM ? 1
                : Math.max(0, (CvV2Config.RANGE_ZERO_MM - d) / (CvV2Config.RANGE_ZERO_MM - CvV2Config.RANGE_FULL_MM));
        double blur = Math.exp(-Math.abs(omegaRadS) / CvV2Config.OMEGA_BLUR_RAD_S);
        double visible = lineOfSight(c, new Point(x, y)) ? 1 : 0;
        return CvV2Config.PD0 * taper * range * blur * visible;
    }

    /**
     * Ball centre on the field -> undistorted pixel {u, v}, or null when it is behind the camera.
     * Same frames as Raytracer: robot x left, y up, z forward; field from pose via Position.toNewFrame.
     */
    public static double[] project(double x, double y, Position pose) {
        VisionConfig.Camera cam = VisionConfig.ARDUCAM;
        VisionConfig.Mount m = cam.mount;
        double dx = x - pose.getX(), dy = y - pose.getY();
        double ct = Math.cos(pose.getTheta()), st = Math.sin(pose.getTheta());
        double fwd = ct * dx + st * dy;     // inverse of Position.toNewFrame
        double right = -st * dx + ct * dy;
        double[] p = {-right - m.xMM, ballRadius() - m.yMM, fwd - m.zMM}; // robot frame, relative to the lens
        double[][] rot = camToRobot(m);
        double cx = 0, cy = 0, cz = 0; // camera (OpenCV) frame = rot^T p
        for (int i = 0; i < 3; i++) {
            cx += rot[i][0] * p[i];
            cy += rot[i][1] * p[i];
            cz += rot[i][2] * p[i];
        }
        if (cz <= 1) {
            return null;
        }
        return new double[]{cam.cx + cam.fx * cx / cz, cam.cy + cam.fy * cy / cz};
    }

    /** Lens position on the field. */
    public static Point cameraPoint(Position pose) {
        VisionConfig.Mount m = VisionConfig.ARDUCAM.mount;
        return new Position(m.zMM, -m.xMM, 0).toNewFrame(pose).toPoint();
    }

    /** True when the camera->ball segment misses every Hive leg and flower (2D boxes). */
    static boolean lineOfSight(Point a, Point b) {
        if (segmentHitsBox(a, b, FieldConfig.HIVE_LEG_LOW_X) || segmentHitsBox(a, b, FieldConfig.HIVE_LEG_HIGH_X)) {
            return false;
        }
        double half = FieldConfig.FLOWER_SIZE_MM / 2;
        for (Point f : new Point[]{FieldConfig.FLOWER_1_POINT, FieldConfig.FLOWER_2_POINT,
                FieldConfig.FLOWER_3_POINT, FieldConfig.FLOWER_4_POINT}) {
            if (segmentHitsBox(a, b, new double[]{f.getX() - half, f.getY() - half, f.getX() + half, f.getY() + half})) {
                return false;
            }
        }
        return true;
    }

    /** Liang-Barsky slab test, box {minX, minY, maxX, maxY}. */
    static boolean segmentHitsBox(Point a, Point b, double[] box) {
        double t0 = 0, t1 = 1;
        double[] p = {-(b.getX() - a.getX()), b.getX() - a.getX(), -(b.getY() - a.getY()), b.getY() - a.getY()};
        double[] q = {a.getX() - box[0], box[2] - a.getX(), a.getY() - box[1], box[3] - a.getY()};
        for (int i = 0; i < 4; i++) {
            if (p[i] == 0) {
                if (q[i] < 0) {
                    return false;
                }
            } else {
                double t = q[i] / p[i];
                if (p[i] < 0) {
                    t0 = Math.max(t0, t);
                } else {
                    t1 = Math.min(t1, t);
                }
                if (t0 > t1) {
                    return false;
                }
            }
        }
        return true;
    }

    /** Same rotation as Raytracer.camToRobot: yaw * pitch * roll * CV_TO_ROBOT. */
    private static double[][] camToRobot(VisionConfig.Mount m) {
        double y = Math.toRadians(m.yawDeg), p = Math.toRadians(m.pitchDeg), r = Math.toRadians(m.rollDeg);
        double[][] rotY = {{Math.cos(y), 0, Math.sin(y)}, {0, 1, 0}, {-Math.sin(y), 0, Math.cos(y)}};
        double[][] rotX = {{1, 0, 0}, {0, Math.cos(p), -Math.sin(p)}, {0, Math.sin(p), Math.cos(p)}};
        double[][] rotZ = {{Math.cos(r), -Math.sin(r), 0}, {Math.sin(r), Math.cos(r), 0}, {0, 0, 1}};
        double[][] cv = {{-1, 0, 0}, {0, -1, 0}, {0, 0, 1}};
        return mul(mul(mul(rotY, rotX), rotZ), cv);
    }

    private static double[][] mul(double[][] a, double[][] b) {
        double[][] c = new double[3][3];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                for (int k = 0; k < 3; k++) {
                    c[i][j] += a[i][k] * b[k][j];
                }
            }
        }
        return c;
    }

    // ponytail: one radius for all balls (pollen); nectar is ~10 mm bigger, shifts pD by a few px only
    static double ballRadius() {
        return VisionConfig.POLLEN_DIAMETER_MM / 2;
    }
}
