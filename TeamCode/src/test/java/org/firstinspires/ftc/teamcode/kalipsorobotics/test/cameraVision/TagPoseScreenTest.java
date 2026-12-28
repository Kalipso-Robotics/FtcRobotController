package org.firstinspires.ftc.teamcode.kalipsorobotics.test.cameraVision;

import static org.junit.Assert.assertSame;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class TagPoseScreenTest {
    /** x/y as % of range, heading as 100 * tan (45 deg = a sideways miss of one range). */
    @Test
    public void percentOfRange_columns() {
        assertEquals("(+10.0%, -5.0%, +100.0%)", TagPoseScreen.pctOfRange(100, -50, 45, 1000));
    }

    @Test
    public void passFail_at30mm_and2deg() {
        assertTrue(TagPoseScreen.pass(-4, 13, 1.1));
        assertTrue(TagPoseScreen.pass(30, -30, 2));
        assertFalse(TagPoseScreen.pass(30.1, 0, 0));
        assertFalse(TagPoseScreen.pass(0, -31, 0));
        assertFalse(TagPoseScreen.pass(0, 0, -2.1));
    }

    @Test
    public void sanityMarks_withinToleranceOrNot() {
        assertEquals("✓", TagPoseScreen.mark(386, 384, 40));
        assertEquals("✓", TagPoseScreen.mark(344, 384, 40));
        assertEquals("✗", TagPoseScreen.mark(343.9, 384, 40));
        assertEquals("✗", TagPoseScreen.mark(Double.NaN, 384, 40));
        assertEquals("✓", TagPoseScreen.markMax(22, 50));
        assertEquals("✗", TagPoseScreen.markMax(50.1, 50));
    }

    @Test
    public void errPct_isTheTagsPoseMinusOdometryOverTheRange() {
        // robot x 1401 vs odometry 1402, y 3095 vs 3088 at 1210 mm range, heading 1.7 vs 0.8 deg
        String s = TagPoseScreen.errPct(1401, 3095, Math.toRadians(1.7), 1402, 3088, Math.toRadians(0.8), 1210);
        assertEquals("(-0.1%, +0.6%, +1.6%)", s);
    }

    @Test
    public void errPct_wrapsHeadingAcross180() {
        String s = TagPoseScreen.errPct(0, 0, Math.toRadians(179), 0, 0, Math.toRadians(-179), 1000);
        assertEquals("(+0.0%, +0.0%, -3.5%)", s);
    }

    /** On RED the turret must aim between blue's own tags (fixed field spots), not at the red Hive. */
    @Test
    public void blueGoal_onRed_isTheBlueCellOnTheRobotsEnd() {
        Point highY = LimelightTagPoseTest.blueGoal(ShooterConfig.TARGET_POINT_1, AllianceColor.RED);
        Point lowY = LimelightTagPoseTest.blueGoal(ShooterConfig.TARGET_POINT_2, AllianceColor.RED);
        double half = FieldConfig.FIELD_MM / 2;
        assertTrue(highY.getY() > half && lowY.getY() < half);
        assertTrue(highY.getX() > half && lowY.getX() > half); // red's Hive is on the low-x side
        assertSame(ShooterConfig.TARGET_POINT_1, LimelightTagPoseTest.blueGoal(ShooterConfig.TARGET_POINT_1, AllianceColor.BLUE));
    }
}
