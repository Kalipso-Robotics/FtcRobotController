package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.configs.AprilTagConfig.*;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.TurretConfig;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagObservation;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.TagLocalizerTest;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.FieldMap;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagFix;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagLocalizer;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

public class HiveStateDetectionActionTest {

    // The tests from here to the "Hive vote" section exercise the OLD solve() (offset path), which stays until T027.

    /** What the Limelight would report (OpenCV camera frame) for a robot at (x, y, heading) with the turret at turretRad. */
    static TagObservation see(int id, boolean cellUp, AllianceColor alliance, double x, double y, double heading, double turretRad) {
        double ct = Math.cos(turretRad), st = Math.sin(turretRad);
        double camRx = TurretConfig.ROBOT_REL_TURRET_POINT.getX() + ct * TURRET_REL_CAM_POS.getX() - st * TURRET_REL_CAM_POS.getY();
        double camRy = TurretConfig.ROBOT_REL_TURRET_POINT.getY() + st * TURRET_REL_CAM_POS.getX() + ct * TURRET_REL_CAM_POS.getY();
        double camX = x + Math.cos(heading) * camRx - Math.sin(heading) * camRy;
        double camY = y + Math.sin(heading) * camRx + Math.cos(heading) * camRy;

        double[] tag = tagFieldXYZ(id, cellUp, alliance);
        double dx = tag[0] - camX, dy = tag[1] - camY, dz = tag[2] - CAM_HEIGHT_MM;
        double yaw = heading + turretRad + TURRET_REL_CAM_POS.getTheta();
        double levelFwd = dx * Math.cos(yaw) + dy * Math.sin(yaw);
        double right = -dx * Math.sin(yaw) + dy * Math.cos(yaw);
        double p = Math.toRadians(CAM_PITCH_DEG);
        double fwd = levelFwd * Math.cos(p) + dz * Math.sin(p);
        double upCam = -levelFwd * Math.sin(p) + dz * Math.cos(p);
        return new TagObservation(id, new Position(0, 0, 0), 0, right, -upCam, fwd);
    }

    private static List<TagObservation> cluster(int[] ids, boolean up, AllianceColor a, double x, double y, double h, double t) {
        List<TagObservation> list = new ArrayList<>();
        for (int id : ids) list.add(see(id, up, a, x, y, h, t));
        return list;
    }

    @Test
    public void tagsThatDisagree_giveNoPosition() {
        double x = 1500, y = 3000, h = Math.toRadians(-90);
        List<TagObservation> list = cluster(new int[]{34, 35}, true, AllianceColor.RED, x, y, h, 0);
        TagObservation off = list.get(1);
        list.set(1, new TagObservation(35, new Position(0, 0, 0), 0, off.getTagRelCamXMM() + 400, off.getTagRelCamYMM(), off.getTagRelCamZMM()));
        assertNull(HiveStateDetectionAction.solve(list, h, 0, AllianceColor.RED).robot);
    }

    /**
     * Hand-built, not from see(): heading 0, turret 0, a tag 1000 mm ahead (level) and 100 mm to the camera's right
     * (OpenCV +x). Field +y is the robot's right at heading 0, so the camera is 1000 mm behind and 100 mm left of the tag.
     */
    @Test
    public void signConventions_handComputed() {
        double[] tag = tagFieldXYZ(34, true, AllianceColor.RED);
        double p = Math.toRadians(CAM_PITCH_DEG), levelFwd = 1000, dz = tag[2] - CAM_HEIGHT_MM;
        double fwd = levelFwd * Math.cos(p) + dz * Math.sin(p);
        double upCam = -levelFwd * Math.sin(p) + dz * Math.cos(p);
        List<TagObservation> list = new ArrayList<>();
        list.add(new TagObservation(34, new Position(0, 0, 0), 0, 100, -upCam, fwd));
        HiveStateDetectionAction.Fix fix = HiveStateDetectionAction.solve(list, 0, 0, AllianceColor.RED);
        assertEquals(tag[0] - 1000 - TurretConfig.ROBOT_REL_TURRET_POINT.getX() - TURRET_REL_CAM_POS.getX(), fix.robot.getX(), 1e-6);
        assertEquals(tag[1] - 100 - TurretConfig.ROBOT_REL_TURRET_POINT.getY() - TURRET_REL_CAM_POS.getY(), fix.robot.getY(), 1e-6);
    }

    /** Turret turned, IMU heading 7 deg wrong: the tags give the true heading and the true x/y anyway. */
    @Test
    public void twoPlusTags_giveHeading_evenWithWrongImuAndTurnedTurret() {
        double x = 1450, y = 2950, h = Math.toRadians(-85), t = Math.toRadians(25);
        double wrongImu = h + Math.toRadians(7);
        HiveStateDetectionAction.Fix fix = HiveStateDetectionAction.solve(
                cluster(cellATagIds(AllianceColor.RED), true, AllianceColor.RED, x, y, h, t), wrongImu, t, AllianceColor.RED);
        assertEquals(h, fix.headingRad, 1e-9);
        assertEquals(x, fix.robot.getX(), 1e-6);
        assertEquals(y, fix.robot.getY(), 1e-6);
    }

    /** Two neighbouring tags (~95 mm apart) are enough. */
    @Test
    public void twoNeighbourTags_giveHeading() {
        double x = 1500, y = 3000, h = Math.toRadians(-95), t = Math.toRadians(-30);
        HiveStateDetectionAction.Fix fix = HiveStateDetectionAction.solve(
                cluster(new int[]{35, 36}, true, AllianceColor.RED, x, y, h, t), h + 0.1, t, AllianceColor.RED);
        assertEquals(h, fix.headingRad, 1e-9);
        assertEquals(x, fix.robot.getX(), 1e-6);
    }

    /** One tag: no heading from vision, x/y uses the IMU heading as before. */
    @Test
    public void oneTag_noHeading() {
        double x = 1500, y = 3000, h = Math.toRadians(-90);
        HiveStateDetectionAction.Fix fix = HiveStateDetectionAction.solve(
                cluster(new int[]{34}, true, AllianceColor.RED, x, y, h, 0), h, 0, AllianceColor.RED);
        assertTrue(Double.isNaN(fix.headingRad));
        assertEquals(x, fix.robot.getX(), 1e-6);
    }

    /** Per-tag details: every used tag reports the same (true) robot x/y. */
    @Test
    public void details_reportEachTagsRobotPosition() {
        double x = 1400, y = 3100, h = Math.toRadians(-80), t = Math.toRadians(-15);
        List<HiveStateDetectionAction.TagDetail> details = new ArrayList<>();
        HiveStateDetectionAction.solve(cluster(cellATagIds(AllianceColor.RED), true, AllianceColor.RED, x, y, h, t), h, t, AllianceColor.RED, details);
        assertEquals(4, details.size());
        for (HiveStateDetectionAction.TagDetail d : details) {
            assertEquals(HiveStateDetectionAction.TagDetail.Status.USED, d.status);
            assertEquals(x, d.robotXMM, 1e-6);
            assertEquals(y, d.robotYMM, 1e-6);
        }
    }

    // ---- Hive vote from the per-tag fixes (TagLocalizer + synthesize), the path the Action now uses ----

    private static List<TagFix> fixes(int[] ids, boolean up, AllianceColor a, double x, double y, double h, double t) {
        FieldMap map = FieldMap.tryLoad();
        List<TagFix> list = new ArrayList<>();
        for (int id : ids) {
            FieldMap.TagPose spot = map.candidates(id)[up ? 0 : 1];
            list.add(TagLocalizer.solve(map, TagLocalizerTest.synthesize(new Position(x, y, h), t, spot, a), t, a));
        }
        return list;
    }

    @Test
    public void ownCellUp_recoversRobotAndGoalState() {
        double x = 1400, y = 3100, h = Math.toRadians(-80), t = Math.toRadians(-15);
        List<TagFix> list = fixes(cellATagIds(AllianceColor.RED), true, AllianceColor.RED, x, y, h, t);
        for (TagFix f : list) {
            assertEquals(x, f.robotInField.getX(), 1);
            assertEquals(y, f.robotInField.getY(), 1);
        }
        HiveStateDetectionAction.Fix fix = HiveStateDetectionAction.vote(list);
        assertEquals(4, fix.tagsUsed);
        assertEquals(HiveStateDetectionAction.Cell.A, fix.upCell);
        assertFalse(fix.tipping);
    }

    @Test
    public void ownCellDown_meansTheOtherCellIsUp() {
        HiveStateDetectionAction.Fix fix = HiveStateDetectionAction.vote(
                fixes(cellATagIds(AllianceColor.RED), false, AllianceColor.RED, 1600, 2700, Math.toRadians(-100), 0.2));
        assertEquals(HiveStateDetectionAction.Cell.B, fix.upCell);
    }

    @Test
    public void blue_opponentTagsLocalizeButSayNothingAboutOurGoal() {
        double x = 2300, y = 700, h = Math.toRadians(95), t = -0.4;
        // Red's far CELL (30-33) seen from the blue frame.
        List<TagFix> list = fixes(new int[]{30, 31, 32, 33}, true, AllianceColor.BLUE, x, y, h, t);
        for (TagFix f : list) {
            assertFalse(f.ours);
            assertEquals(x, f.robotInField.getX(), 1);
            assertEquals(y, f.robotInField.getY(), 1);
        }
        HiveStateDetectionAction.Fix fix = HiveStateDetectionAction.vote(list);
        assertNull(fix.upCell);
        assertEquals(0, fix.tagsUsed);
        assertFalse(fix.tipping);
    }

    @Test
    public void tagHalfwayThroughATip_isBetween_andCallsTipping() {
        FieldMap map = FieldMap.tryLoad();
        Position robot = new Position(1500, 3000, Math.toRadians(-90));
        TagObservation o = TagLocalizerTest.synthesize(robot, 0, map.candidates(34)[0], AllianceColor.RED);
        double midDrop = (map.candidates(34)[0].pos[2] - map.candidates(34)[1].pos[2]) * 1000 / 2;
        // Same view but the tag sits halfway between its up and down heights: shift it straight down in the camera frame.
        double p = Math.toRadians(CAM_PITCH_DEG);
        TagObservation tipping = new TagObservation(34, new Position(0, 0, 0), 0, o.getTagRelCamXMM(),
                o.getTagRelCamYMM() + midDrop * Math.cos(p), o.getTagRelCamZMM() - midDrop * Math.sin(p), o.getCamInTagM());
        TagFix f = TagLocalizer.solve(map, tipping, 0, AllianceColor.RED);
        assertEquals(TagFix.Status.BETWEEN, f.status);
        assertNull(f.robotInField);
        List<TagFix> list = new ArrayList<>();
        list.add(f);
        HiveStateDetectionAction.Fix fix = HiveStateDetectionAction.vote(list);
        assertNull(fix.upCell);
        assertTrue(fix.tipping);
    }

    /** One stray tag between the bands must not call a tip when the others agree on a Cell. */
    @Test
    public void oneStrayBetweenTag_doesNotOverrideAgreement() {
        List<TagFix> list = fixes(cellATagIds(AllianceColor.RED), true, AllianceColor.RED, 1500, 3000, Math.toRadians(-90), 0);
        TagFix stray = new TagFix(34, 0);
        stray.status = TagFix.Status.BETWEEN;
        stray.ours = true;
        list.set(0, stray);
        HiveStateDetectionAction.Fix fix = HiveStateDetectionAction.vote(list);
        assertEquals(HiveStateDetectionAction.Cell.A, fix.upCell);
        assertFalse(fix.tipping);
    }

    @Test
    public void nonHiveTags_areIgnored() {
        TagObservation o = new TagObservation(24, new Position(0, 0, 0), 0, 0, -500, 2000);
        List<TagFix> list = new ArrayList<>();
        list.add(TagLocalizer.solve(FieldMap.tryLoad(), o, 0, AllianceColor.RED));
        assertNull(list.get(0).robotInField);
        assertEquals(0, HiveStateDetectionAction.vote(list).tagsUsed);
    }

    /** The vote needs no field map: heights alone (AprilTagConfig.cellTagHeightMm). */
    @Test
    public void voteWorksWithoutAFieldMap() {
        FieldMap map = FieldMap.tryLoad();
        List<TagFix> list = new ArrayList<>();
        for (int id : cellATagIds(AllianceColor.RED)) {
            TagObservation o = TagLocalizerTest.synthesize(new Position(1500, 3000, Math.toRadians(-90)), 0, map.candidates(id)[0], AllianceColor.RED);
            list.add(TagLocalizer.solve(null, o, 0, AllianceColor.RED));
        }
        assertEquals(HiveStateDetectionAction.Cell.A, HiveStateDetectionAction.vote(list).upCell);
    }

    // ---- Which Cell is up: ANY of the four tags of the Cell we look at, at any distance ----

    private static List<TagObservation> oneTag(int id, double distMm) {
        List<TagObservation> list = new ArrayList<>();
        list.add(new TagObservation(id, new Position(0, 0, 0), 0, 0, 0, distMm));
        return list;
    }

    private static void assertAnyTagMeansUp(HiveStateDetectionAction.Cell cell, AllianceColor alliance, int... ids) {
        for (int id : ids) {
            for (double distMm : new double[]{900, 1500}) {
                assertEquals("tag " + id + " at " + distMm, cell, HiveStateDetectionAction.upVote(oneTag(id, distMm), cell, alliance));
            }
        }
    }

    @Test
    public void anyOneTagOfTheLookedAtCell_meansItIsUp() {
        assertAnyTagMeansUp(HiveStateDetectionAction.Cell.A, AllianceColor.RED, 34, 35, 36, 37);
        assertAnyTagMeansUp(HiveStateDetectionAction.Cell.B, AllianceColor.RED, 30, 31, 32, 33);
        assertAnyTagMeansUp(HiveStateDetectionAction.Cell.A, AllianceColor.BLUE, 42, 43, 44, 45);
        assertAnyTagMeansUp(HiveStateDetectionAction.Cell.B, AllianceColor.BLUE, 38, 39, 40, 41);
    }

    @Test
    public void noTagOfTheLookedAtCell_meansTheOtherCellIsUp() {
        HiveStateDetectionAction.Cell a = HiveStateDetectionAction.Cell.A, b = HiveStateDetectionAction.Cell.B;
        assertEquals(b, HiveStateDetectionAction.upVote(new ArrayList<>(), a, AllianceColor.RED));
        assertEquals(b, HiveStateDetectionAction.upVote(oneTag(30, 1500), a, AllianceColor.RED));  // our other Cell
        assertEquals(b, HiveStateDetectionAction.upVote(oneTag(42, 1500), a, AllianceColor.RED));  // the opponent's Cell
        assertEquals(a, HiveStateDetectionAction.upVote(oneTag(38, 1500), b, AllianceColor.RED));
    }
}
