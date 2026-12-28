package org.firstinspires.ftc.teamcode.kalipsorobotics.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.FieldMap;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagFix;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagLocalizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagObservation;
import org.junit.Test;

public class TagLocalizerTest {
    private static final double C = FieldConfig.FIELD_MM / 2;
    private static final AllianceColor[] ALLIANCES = {AllianceColor.RED, AllianceColor.BLUE};

    private static FieldMap map() {
        FieldMap m = FieldMap.tryLoad();
        assertNotNull(FieldMap.loadError, m);
        return m;
    }

    /** What the Limelight would report for the robot at robotPose (alliance frame) with the turret at turretRad. */
    public static TagObservation synthesize(Position robotPose, double turretRad, FieldMap.TagPose tag, AllianceColor alliance) {
        return synthesize(robotPose, turretRad, tag, alliance, 0);
    }

    /** Same, with the real camera camHeightErrMm higher than AprilTagConfig.CAM_HEIGHT_MM says. */
    public static TagObservation synthesize(Position robotPose, double turretRad, FieldMap.TagPose tag, AllianceColor alliance,
                                            double camHeightErrMm) {
        // Forwards through the DECODE chain: camera in turret -> turret in robot -> robot in field (alliance frame).
        Position turretInRobot = new Position(TurretConfig.ROBOT_REL_TURRET_POINT.getX(), TurretConfig.ROBOT_REL_TURRET_POINT.getY(), turretRad);
        Position camAlliance = AprilTagConfig.TURRET_REL_CAM_POS.toNewFrame(turretInRobot).toNewFrame(robotPose);
        // Blue is the red field turned 180 deg about the centre.
        Position camRed = alliance == AllianceColor.BLUE
                ? new Position(2 * C - camAlliance.getX(), 2 * C - camAlliance.getY(), camAlliance.getTheta() + Math.PI) : camAlliance;
        // To the fmap frame (metres): x_ll = (y - C)/1000, y_ll = (x - C)/1000, yaw_ll = pi/2 - theta.
        double[] cam = {(camRed.getY() - C) / 1000, (camRed.getX() - C) / 1000, (AprilTagConfig.CAM_HEIGHT_MM + camHeightErrMm) / 1000};
        double yaw = Math.PI / 2 - camRed.getTheta();
        double pitch = Math.toRadians(AprilTagConfig.CAM_PITCH_DEG);
        double sp = Math.sin(pitch), cp = Math.cos(pitch);
        double[] right = {Math.sin(yaw), -Math.cos(yaw), 0};   // clockwise of forward, seen from above
        double[] down = {sp * Math.cos(yaw), sp * Math.sin(yaw), -cp};
        double[] optical = {cp * Math.cos(yaw), cp * Math.sin(yaw), sp};
        double[] d = {tag.pos[0] - cam[0], tag.pos[1] - cam[1], tag.pos[2] - cam[2]};
        double tx = dot(d, right) * 1000, ty = dot(d, down) * 1000, tz = dot(d, optical) * 1000;
        // Camera in tag axes (R^T (cam - tag)), then back into Limelight target axes (A^T).
        double[] pTag = new double[3];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) pTag[i] += tag.rot[j][i] * (cam[j] - tag.pos[j]);
        }
        double[] p = new double[3];
        for (int k = 0; k < 3; k++) {
            for (int i = 0; i < 3; i++) p[k] += AprilTagConfig.AXES_TARGET_TO_TAG[i][k] * pTag[i];
        }
        return new TagObservation(tag.id, new Position(0, 0, 0), 0, tx, ty, tz, p);
    }

    private static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    private static TagFix.Status statusOf(boolean up) {
        return up ? TagFix.Status.UP : TagFix.Status.DOWN;
    }

    @Test
    public void roundTrip_everyTagCandidateTurretAndAlliance() {
        FieldMap m = map();
        Position robot = new Position(1500, 2300, Math.toRadians(-83));
        int checked = 0;
        for (AllianceColor a : ALLIANCES) {
            for (int id = 30; id <= 45; id++) {
                for (FieldMap.TagPose tag : m.candidates(id)) {
                    for (int deg = -90; deg <= 90; deg += 30) {
                        double turret = Math.toRadians(deg);
                        TagFix fix = TagLocalizer.solve(m, synthesize(robot, turret, tag, a), turret, a);
                        String why = a + " id " + id + " up=" + tag.cellUp + " turret " + deg;
                        assertEquals(why, statusOf(tag.cellUp), fix.status);
                        assertNotNull(why, fix.robotInField);
                        assertEquals(why, robot.getX(), fix.robotInField.getX(), 1);
                        assertEquals(why, robot.getY(), fix.robotInField.getY(), 1);
                        assertEquals(why, 0, Math.toDegrees(MathFunctions.angleWrapRad(fix.robotInField.getTheta() - robot.getTheta())), 0.1);
                        assertEquals(why, AprilTagConfig.CAM_HEIGHT_MM, fix.camZMm, 1);
                        // The R4b path: tag on the field minus the tag in the robot frame turned by the true heading.
                        double c = Math.cos(robot.getTheta()), s = Math.sin(robot.getTheta());
                        assertEquals(why, robot.getX(), fix.tagFieldXY[0] - (fix.tagInRobotXY[0] * c - fix.tagInRobotXY[1] * s), 1);
                        assertEquals(why, robot.getY(), fix.tagFieldXY[1] - (fix.tagInRobotXY[0] * s + fix.tagInRobotXY[1] * c), 1);
                        assertEquals(why, AprilTagConfig.ownCellOf(id, a) != 0, fix.ours);
                        checked++;
                    }
                }
            }
        }
        assertEquals(2 * 16 * 2 * 7, checked);
    }

    @Test
    public void roundTrip_otherRobotHeadings() {
        FieldMap m = map();
        for (double deg : new double[]{-179, -120, -10, 0, 45, 90, 179}) {
            Position robot = new Position(1200, 3000, Math.toRadians(deg));
            FieldMap.TagPose tag = m.candidates(36)[0];
            TagFix fix = TagLocalizer.solve(m, synthesize(robot, 0.2, tag, AllianceColor.RED), 0.2, AllianceColor.RED);
            assertEquals(0, Math.toDegrees(MathFunctions.angleWrapRad(fix.robotInField.getTheta() - robot.getTheta())), 0.1);
            assertEquals(1200, fix.robotInField.getX(), 1);
        }
    }

    @Test
    public void cameraHeightOff200_isBetween() {
        FieldMap m = map();
        Position robot = new Position(1500, 2300, Math.toRadians(-83));
        for (FieldMap.TagPose tag : m.candidates(34)) {
            TagFix fix = TagLocalizer.solve(m, synthesize(robot, 0, tag, AllianceColor.RED, 200), 0, AllianceColor.RED);
            assertEquals(TagFix.Status.BETWEEN, fix.status);
            assertNull(fix.robotInField);
        }
    }

    @Test
    public void closest_keepsOnlyTheNearestTagsThatHaveAPose() {
        java.util.List<TagFix> fixes = new java.util.ArrayList<>();
        double[] dists = {1.9, 1.6, 2.2, 1.7};
        for (int i = 0; i < dists.length; i++) {
            TagFix f = new TagFix(30 + i, 0);
            f.distM = dists[i];
            f.robotInField = new Position(300, 300, 0);
            f.tagFieldXY = new double[]{0, 0};
            fixes.add(f);
        }
        TagFix noPose = new TagFix(34, 0); // closest of all, but no pose (e.g. BETWEEN): never picked
        noPose.distM = 1.0;
        fixes.add(noPose);

        java.util.List<TagFix> picked = TagLocalizer.closest(fixes, 2, 300, 300);
        assertEquals(2, picked.size());
        assertEquals(31, picked.get(0).id); // 1.6 m
        assertEquals(33, picked.get(1).id); // 1.7 m
        assertTrue(picked.get(0).usedForPose && picked.get(1).usedForPose);
        assertFalse(fixes.get(0).usedForPose || noPose.usedForPose);
    }

    @Test
    public void flippedReading_cameraHeightOff70_isRejectedButStillVotes() {
        FieldMap m = map();
        Position robot = new Position(1500, 2300, Math.toRadians(-83));
        for (FieldMap.TagPose tag : m.candidates(34)) {
            TagFix fix = TagLocalizer.solve(m, synthesize(robot, 0, tag, AllianceColor.RED, 70), 0, AllianceColor.RED);
            assertTrue(fix.status == TagFix.Status.UP || fix.status == TagFix.Status.DOWN); // within the 120 mm band
            assertEquals("camZ", fix.rejected);
            assertTrue(TagLocalizer.closest(java.util.Collections.singletonList(fix), 2, 1500, 2300).isEmpty());
        }
    }

    @Test
    public void quadrant_dropsPosesAcrossAHalfLine_unlessOdometryIsNearIt() {
        double c = FieldConfig.FIELD_MM / 2;
        TagFix across = posed(30, 1.5, c + 400, 300);   // odometry at (300, 300): x crosses the half line
        TagFix same = posed(31, 1.6, 350, 280);
        java.util.List<TagFix> picked = TagLocalizer.closest(java.util.Arrays.asList(across, same), 2, 300, 300);
        assertEquals(1, picked.size());
        assertEquals(31, picked.get(0).id);
        assertEquals("quadrant", across.rejected);

        TagFix nearMiddle = posed(32, 1.5, c + 100, 300); // odometry 150 mm short of the half line: x not checked
        assertEquals(1, TagLocalizer.closest(java.util.Collections.singletonList(nearMiddle), 2, c - 150, 300).size());
    }

    private static TagFix posed(int id, double distM, double x, double y) {
        TagFix f = new TagFix(id, 0);
        f.distM = distM;
        f.robotInField = new Position(x, y, 0);
        f.tagFieldXY = new double[]{0, 0};
        return f;
    }

    @Test
    public void nonHiveId_isUnknown() {
        TagObservation o = new TagObservation(24, new Position(0, 0, 0), 0, 0, -500, 2000);
        TagFix fix = TagLocalizer.solve(map(), o, 0, AllianceColor.RED);
        assertEquals(TagFix.Status.UNKNOWN_ID, fix.status);
        assertNull(fix.robotInField);
    }

    @Test
    public void opponentTag_givesPoseButIsNotOurs() {
        FieldMap m = map();
        Position robot = new Position(2300, 700, Math.toRadians(95));
        FieldMap.TagPose tag = m.candidates(30)[0]; // red's far Cell, seen by blue
        TagFix fix = TagLocalizer.solve(m, synthesize(robot, -0.4, tag, AllianceColor.BLUE), -0.4, AllianceColor.BLUE);
        assertFalse(fix.ours);
        assertEquals(TagFix.Status.UP, fix.status);
        assertEquals(2300, fix.robotInField.getX(), 1);
        assertEquals(700, fix.robotInField.getY(), 1);
    }

    @Test
    public void upDownPick_usesOnlyT_soWrongAxesStillGiveTheRightStatus() {
        FieldMap m = map();
        double[][] wrong = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
        Position robot = new Position(1500, 2300, Math.toRadians(-83));
        for (FieldMap.TagPose tag : m.candidates(35)) {
            TagFix fix = TagLocalizer.solve(m, synthesize(robot, 0, tag, AllianceColor.RED), 0, AllianceColor.RED, wrong);
            assertEquals(statusOf(tag.cellUp), fix.status);
        }
    }

    @Test
    public void nullFieldMap_stillVotesFromTagHeights_butGivesNoPose() {
        FieldMap m = map();
        Position robot = new Position(1500, 2300, Math.toRadians(-83));
        for (FieldMap.TagPose tag : m.candidates(35)) {
            TagFix fix = TagLocalizer.solve(null, synthesize(robot, 0, tag, AllianceColor.RED), 0, AllianceColor.RED);
            assertEquals(statusOf(tag.cellUp), fix.status);
            assertNull(fix.robotInField);
        }
    }

    /**
     * Research R4b: PnP rotation noise times range. 1.5 m from tag 34 (UP), p rotated 3 deg about the target y axis,
     * t scaled 1%. The two-pass x/y (true heading) must stay within 30 mm; the p-based x/y is only reported.
     */
    @Test
    public void perturbation_twoPassBeatsPBased_at1500mm() {
        FieldMap m = map();
        FieldMap.TagPose tag = m.candidates(34)[0];
        double[] xy = FieldMap.toAllianceXY(tag, AllianceColor.RED);
        // robot 1.5 m from the tag (horizontal), on its -y side, looking along +y (theta = pi/2), turret 0
        double heading = Math.PI / 2;
        Position robot = new Position(xy[0] - 40, xy[1] - 1500, heading);
        TagObservation clean = synthesize(robot, 0, tag, AllianceColor.RED);
        double rad = Math.toRadians(3), c = Math.cos(rad), s = Math.sin(rad);
        double[] p0 = clean.getCamInTagM();
        // p rotated 3 deg about each target axis in turn (PnP does not say which way it errs).
        double[][] pRots = {
                {p0[0], c * p0[1] - s * p0[2], s * p0[1] + c * p0[2]},   // about target x
                {c * p0[0] + s * p0[2], p0[1], -s * p0[0] + c * p0[2]},  // about target y
                {c * p0[0] - s * p0[1], s * p0[0] + c * p0[1], p0[2]}};  // about target z
        String[] names = {"x_t", "y_t", "z_t"};
        double ch = Math.cos(robot.getTheta()), sh = Math.sin(robot.getTheta());
        for (int k = 0; k < 3; k++) {
            TagObservation noisy = new TagObservation(34, clean.getCamRelTagPos(), 0,
                    clean.getTagRelCamXMM() * 1.01, clean.getTagRelCamYMM() * 1.01, clean.getTagRelCamZMM() * 1.01, pRots[k]);
            TagFix fix = TagLocalizer.solve(m, noisy, 0, AllianceColor.RED);
            assertEquals(TagFix.Status.UP, fix.status);
            double r4bX = fix.tagFieldXY[0] - (fix.tagInRobotXY[0] * ch - fix.tagInRobotXY[1] * sh);
            double r4bY = fix.tagFieldXY[1] - (fix.tagInRobotXY[0] * sh + fix.tagInRobotXY[1] * ch);
            double r4bErr = Math.hypot(r4bX - robot.getX(), r4bY - robot.getY());
            double pErr = Math.hypot(fix.robotInField.getX() - robot.getX(), fix.robotInField.getY() - robot.getY());
            double pHeadingErr = Math.toDegrees(MathFunctions.angleWrapRad(fix.robotInField.getTheta() - robot.getTheta()));
            System.out.printf("PERTURB p rotated 3deg about %s + t x1.01 at 1.5 m: R4b xy err = %.1f mm (dx %.1f, dy %.1f); p-based xy err = %.1f mm; p-based heading err = %.2f deg%n",
                    names[k], r4bErr, r4bX - robot.getX(), r4bY - robot.getY(), pErr, pHeadingErr);
            assertTrue("R4b error " + r4bErr, r4bErr <= 30);
        }
    }
}
