package org.firstinspires.ftc.teamcode.kalipsorobotics.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagFix;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.VisionPose;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.VisionWindow;
import org.junit.Test;

public class VisionWindowTest {
    private static final long T0 = 1_000_000_000_000L;
    private static final long MS = 1_000_000L;

    /** A sample whose tag is at (fx, fy) and (a, b) from the robot in its own frame, heading th; p-based pose (xp, yp, th). */
    private static TagFix fix(double th, double fx, double fy, double a, double b, double xp, double yp) {
        TagFix f = new TagFix(34, 0);
        f.status = TagFix.Status.UP;
        f.robotInField = new Position(xp, yp, th);
        f.tagFieldXY = new double[]{fx, fy};
        f.tagInRobotXY = new double[]{a, b};
        return f;
    }

    /** A sample at robot (x, y, th) seeing a tag at (a, b) in the robot frame; the field spot follows. */
    private static TagFix at(double x, double y, double th, double a, double b) {
        double c = Math.cos(th), s = Math.sin(th);
        return fix(th, x + a * c - b * s, y + a * s + b * c, a, b, x, y);
    }

    @Test
    public void oneFlippedSampleAmong8_doesNotMoveTheMedian() {
        VisionWindow w = new VisionWindow();
        for (int i = 0; i < 7; i++) w.offer(at(1000, 2000, 0.1, 300, -100), T0 + i * MS, true, true);
        w.offer(at(1900, 2500, 2.9, 300, -100), T0 + 7 * MS, true, true);
        VisionPose v = w.median(T0 + 8 * MS);
        assertEquals(8, v.samples);
        assertEquals(1000, v.pose.getX(), 1);
        assertEquals(2000, v.pose.getY(), 1);
        assertEquals(0.1, v.pose.getTheta(), 1e-9);
    }

    @Test
    public void spreadIsTheFarthestSample() {
        VisionWindow w = new VisionWindow();
        for (int i = 0; i < 5; i++) w.offer(at(1000, 2000, 0.1, 300, -100), T0 + i * MS, true, true);
        TagFix off = at(1000, 2000, 0.1, 300, -100);
        off.tagFieldXY[0] += 40; // this tag says the robot is 40 mm further along x
        off.robotInField = new Position(1040, 2000, 0.1 + Math.toRadians(2));
        w.offer(off, T0 + 5 * MS, true, true);
        VisionPose v = w.median(T0 + 6 * MS);
        assertEquals(40, v.spreadMm, 1e-6);
        assertEquals(2, v.spreadDeg, 1e-6);
    }

    @Test
    public void oldSamplesDropOut() {
        VisionWindow w = new VisionWindow();
        w.offer(at(0, 0, 0, 100, 0), T0, true, true);
        w.offer(at(1000, 2000, 0, 100, 0), T0 + 600 * MS, true, true);
        w.offer(at(1000, 2000, 0, 100, 0), T0 + 900 * MS, true, true);
        long limit = (long) AprilTagConfig.REZERO_WINDOW_MS * MS;
        assertEquals(3, w.median(T0 + limit).samples);              // the first is exactly at the limit: still in
        VisionPose v = w.median(T0 + limit + 1 * MS);
        assertEquals(2, v.samples);
        assertEquals(1000, v.pose.getX(), 1e-9);
    }

    @Test
    public void thetaNearPlusMinus180_medianWraps() {
        VisionWindow w = new VisionWindow();
        double[] degs = {179, 179.5, -179};
        for (int i = 0; i < 3; i++) w.offer(at(500, 500, Math.toRadians(degs[i]), 100, 0), T0 + i * MS, true, true);
        VisionPose v = w.median(T0 + 5 * MS);
        assertEquals(0, Math.toDegrees(MathFunctions.angleWrapRad(v.pose.getTheta() - Math.toRadians(179.5))), 1e-6);
    }

    @Test
    public void the65thSampleOverwritesTheOldest() {
        VisionWindow w = new VisionWindow();
        w.offer(at(1000, 2000, 1.0, 300, 0), T0, true, true); // the odd one out, oldest
        for (int i = 1; i < 65; i++) w.offer(at(1000, 2000, 0.2, 300, 0), T0 + i * MS, true, true);
        VisionPose v = w.median(T0 + 70 * MS);
        assertEquals(64, v.samples);
        assertEquals(0, v.spreadDeg, 1e-9); // the 1.0 rad sample is gone
    }

    @Test
    public void twoPass_xyFromTagFieldMinusRotatedTagInRobot_posePIsSinglePass() {
        VisionWindow w = new VisionWindow();
        for (int i = 0; i < 7; i++) w.offer(fix(0, 1000, 2000, 300, -100, 650, 2150), T0 + i * MS, true, true);
        VisionPose v = w.median(T0 + 8 * MS);
        assertEquals(700, v.pose.getX(), 1e-9);
        assertEquals(2100, v.pose.getY(), 1e-9);
        assertEquals(650, v.poseP.getX(), 1e-9);
        assertEquals(2150, v.poseP.getY(), 1e-9);
    }

    @Test
    public void gating_robotMovingClears_turretMovingAddsNothing() {
        VisionWindow w = new VisionWindow();
        for (int i = 0; i < 3; i++) w.offer(at(1000, 2000, 0, 100, 0), T0 + i * MS, true, true);
        w.offer(at(1000, 2000, 0, 100, 0), T0 + 3 * MS, true, false); // turret moving
        assertEquals(3, w.median(T0 + 4 * MS).samples);
        w.offer(at(1000, 2000, 0, 100, 0), T0 + 4 * MS, false, true); // robot moving
        VisionPose v = w.median(T0 + 5 * MS);
        assertEquals(0, v.samples);
        assertNotNull(v);
    }

    @Test
    public void clearEmptiesTheWindow() {
        VisionWindow w = new VisionWindow();
        w.offer(at(1000, 2000, 0, 100, 0), T0, true, true);
        w.clear();
        assertEquals(0, w.median(T0 + MS).samples);
    }

    @Test
    public void poseOdoHeading_usesTheOdometryHeadingForXy() {
        // The vision heading says 0.1 rad, odometry says 0.0: x/y with odometry's heading must use 0.0, not 0.1.
        VisionWindow w = new VisionWindow();
        for (int i = 0; i < 6; i++) w.offer(at(1000, 2000, 0.1, 300, -100), T0 + i * MS, true, true);
        VisionPose v = w.median(T0 + 6 * MS, 0.0);
        double fx = 1000 + 300 * Math.cos(0.1) + 100 * Math.sin(0.1);
        double fy = 2000 + 300 * Math.sin(0.1) - 100 * Math.cos(0.1);
        assertEquals(fx - 300, v.poseOdoHeading.getX(), 1e-6);
        assertEquals(fy + 100, v.poseOdoHeading.getY(), 1e-6);
        assertEquals(0.0, v.poseOdoHeading.getTheta(), 1e-12);
        assertEquals(1000, v.pose.getX(), 1e-6); // the vision-heading x/y is unchanged
    }
}
