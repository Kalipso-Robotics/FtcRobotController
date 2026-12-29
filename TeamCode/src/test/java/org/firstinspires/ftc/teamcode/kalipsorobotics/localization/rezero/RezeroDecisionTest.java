package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero.RezeroDecision;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.rezero.RezeroDecision.RezeroResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.VisionPose;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import static org.junit.Assert.assertSame;

public class RezeroDecisionTest {
    private static final Position ODO = new Position(1400, 3090, Math.toRadians(1));

    private static VisionPose vision(double thetaDeg, int samples, double spreadMm, double spreadDeg) {
        Position p = new Position(1398, 3101, Math.toRadians(thetaDeg));
        Position withOdoHeading = new Position(1395, 3105, ODO.getTheta()); // the same tags, x/y worked out with odometry's heading
        return new VisionPose(p, p, withOdoHeading, samples, spreadMm, spreadDeg);
    }

    private static RezeroResult decide(VisionPose v, double speed, double turn, boolean turretMoving, boolean allowHeading) {
        return RezeroDecision.decide(v, ODO, speed, turn, turretMoving, allowHeading);
    }

    private static void assertSkipped(RezeroResult r, RezeroDecision.Reason why) {
        assertFalse(r.applied);
        assertEquals(why, r.reason);
        assertNull(r.heading);
    }

    @Test
    public void noFieldMap_comesFirst_evenWhileMoving() {
        assertSkipped(decide(null, 500, 90, true, true), RezeroDecision.Reason.NO_FIELD_MAP);
    }

    @Test
    public void robotMoving_at21mmPerS_and6DegPerS() {
        VisionPose v = vision(1.9, 38, 20, 1);
        assertSkipped(decide(v, 21, 0, false, true), RezeroDecision.Reason.ROBOT_MOVING);
        assertSkipped(decide(v, 0, 6, false, true), RezeroDecision.Reason.ROBOT_MOVING);
        assertTrue(decide(v, 20, 5, false, true).applied);
    }

    @Test
    public void turretMoving() {
        assertSkipped(decide(vision(1.9, 38, 20, 1), 0, 0, true, true), RezeroDecision.Reason.TURRET_MOVING);
    }

    @Test
    public void fewSamples_at5_andEmptyWindow() {
        assertSkipped(decide(vision(1.9, 5, 20, 1), 0, 0, false, true), RezeroDecision.Reason.FEW_SAMPLES);
        assertSkipped(decide(new VisionPose(null, null, 0, 0, 0), 0, 0, false, true), RezeroDecision.Reason.FEW_SAMPLES);
        assertTrue(decide(vision(1.9, 6, 20, 1), 0, 0, false, true).applied);
    }

    @Test
    public void tagsDisagree_at51mm_and3point1deg() {
        assertSkipped(decide(vision(1.9, 38, 51, 1), 0, 0, false, true), RezeroDecision.Reason.TAGS_DISAGREE);
        assertSkipped(decide(vision(1.9, 38, 20, 3.1), 0, 0, false, true), RezeroDecision.Reason.TAGS_DISAGREE);
        assertTrue(decide(vision(1.9, 38, 50, 3), 0, 0, false, true).applied);
    }

    @Test
    public void gateOrder_isMoving_thenTurret_thenSamples_thenSpread() {
        VisionPose bad = vision(1.9, 2, 90, 9);
        assertSkipped(decide(bad, 50, 0, true, true), RezeroDecision.Reason.ROBOT_MOVING);
        assertSkipped(decide(bad, 0, 0, true, true), RezeroDecision.Reason.TURRET_MOVING);
        assertSkipped(decide(bad, 0, 0, false, true), RezeroDecision.Reason.FEW_SAMPLES);
    }

    @Test
    public void ok_writesXYTheta() {
        RezeroResult r = decide(vision(1.9, 38, 20, 1), 0, 0, false, true);
        assertTrue(r.applied);
        assertEquals(RezeroDecision.Reason.OK, r.reason);
        assertEquals(RezeroDecision.Heading.APPLIED, r.heading);
        assertEquals(1398, r.to.getX(), 1e-9);
        assertEquals(3101, r.to.getY(), 1e-9);
        assertEquals(Math.toRadians(1.9), r.to.getTheta(), 1e-9);
        assertEquals(ODO.getX(), r.from.getX(), 1e-9);
        assertEquals(0, r.rewrites);
    }

    @Test
    public void headingTooBig_keepsOdometryTheta_butWritesXY() {
        RezeroResult r = decide(vision(7, 38, 20, 1), 0, 0, false, true); // 6 deg from odometry (1 deg) > 5
        assertTrue(r.applied);
        assertEquals(RezeroDecision.Heading.TOO_BIG, r.heading);
        assertEquals(1395, r.to.getX(), 1e-9); // x/y worked out with odometry heading (vision heading rejected)
        assertEquals(ODO.getTheta(), r.to.getTheta(), 1e-9);
    }

    @Test
    public void headingTooBig_wrapsAcrossPlusMinus180() {
        Position odo = new Position(0, 0, Math.toRadians(179));
        RezeroResult r = RezeroDecision.decide(vision(-179, 38, 20, 1), odo, 0, 0, false, true); // only 2 deg apart
        assertEquals(RezeroDecision.Heading.APPLIED, r.heading);
    }

    @Test
    public void headingOffAfterShot_whenNotAllowed() {
        RezeroResult r = decide(vision(1.9, 38, 20, 1), 0, 0, false, false);
        assertTrue(r.applied);
        assertEquals(RezeroDecision.Heading.OFF_AFTER_SHOT, r.heading);
        assertEquals(ODO.getTheta(), r.to.getTheta(), 1e-9);
        assertEquals(1395, r.to.getX(), 1e-9); // x/y worked out with odometry heading (heading not allowed)
    }

    @Test
    public void staleVisionPose_countsAsNoSamples() {
        // Frames stopped arriving (Limelight unplugged / stalled): the last median must not be trusted.
        VisionPose v = vision(1.9, 38, 20, 1);
        assertSame(v, RezeroDecision.freshOrEmpty(v, AprilTagConfig.REZERO_WINDOW_MS));
        VisionPose stale = RezeroDecision.freshOrEmpty(v, AprilTagConfig.REZERO_WINDOW_MS + 1);
        assertEquals(0, stale.samples);
        assertSkipped(decide(stale, 0, 0, false, true), RezeroDecision.Reason.FEW_SAMPLES);
        assertEquals(0, RezeroDecision.freshOrEmpty(null, 0).samples); // nothing published yet = no samples
    }

    @Test
    public void headingNotApplied_writesXyWorkedOutWithOdometryHeading() {
        // A wrong vision heading must not leak into x/y when the heading itself is rejected or not allowed.
        RezeroResult tooBig = decide(vision(11, 38, 20, 1), 0, 0, false, true);
        assertEquals(RezeroDecision.Heading.TOO_BIG, tooBig.heading);
        assertEquals(1395, tooBig.to.getX(), 1e-9);
        assertEquals(3105, tooBig.to.getY(), 1e-9);
        assertEquals(ODO.getTheta(), tooBig.to.getTheta(), 1e-12);
        RezeroResult afterShot = decide(vision(1.9, 38, 20, 1), 0, 0, false, false);
        assertEquals(RezeroDecision.Heading.OFF_AFTER_SHOT, afterShot.heading);
        assertEquals(1395, afterShot.to.getX(), 1e-9);
        assertEquals(3105, afterShot.to.getY(), 1e-9);
    }

    @Test
    public void headingApplied_writesTheVisionPose() {
        RezeroResult r = decide(vision(1.9, 38, 20, 1), 0, 0, false, true);
        assertEquals(RezeroDecision.Heading.APPLIED, r.heading);
        assertEquals(1398, r.to.getX(), 1e-9);
        assertEquals(3101, r.to.getY(), 1e-9);
        assertEquals(Math.toRadians(1.9), r.to.getTheta(), 1e-12);
    }

    @Test
    public void rezeroInput_noFieldMapOnlyWhenTheMapsFailedToLoad() {
        assertNull(RezeroDecision.rezeroInput(false, vision(1.9, 38, 20, 1), 0));            // maps missing -> NO_FIELD_MAP
        assertEquals(0, RezeroDecision.rezeroInput(true, null, 0).samples);                  // maps fine, no frame yet -> FEW_SAMPLES
        VisionPose v = vision(1.9, 38, 20, 1);
        assertSame(v, RezeroDecision.rezeroInput(true, v, 10));
    }

    @Test
    public void needsRewrite_whenThePoseIsCloserToTheOldOneThanToTheWrittenOne() {
        Position from = new Position(1400, 3090, Math.toRadians(1));
        Position to = new Position(1420, 3100, Math.toRadians(2.5));            // a typical parked fix: 22 mm, 1.5 deg
        assertTrue(RezeroDecision.needsRewrite(new Position(1401, 3090, Math.toRadians(1)), from, to));   // write lost
        assertFalse(RezeroDecision.needsRewrite(new Position(1419, 3100, Math.toRadians(2.5)), from, to)); // write kept
        assertTrue(RezeroDecision.needsRewrite(new Position(1420, 3100, Math.toRadians(1)), from, to));   // heading write lost
        assertFalse(RezeroDecision.needsRewrite(from, from, from));                                        // nothing to fix
    }
}
