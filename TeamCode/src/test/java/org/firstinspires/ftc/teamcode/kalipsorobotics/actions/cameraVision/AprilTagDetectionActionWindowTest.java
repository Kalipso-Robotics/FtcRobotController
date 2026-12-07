package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AprilTagCamera;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.HiveTagLocalizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagObservation;
import org.junit.Before;
import org.junit.Test;

import java.util.Collections;
import java.util.List;

/**
 * Checks the sliding window in AprilTagDetectionAction without hardware: frames are fed in by hand with a made-up clock.
 */
public class AprilTagDetectionActionWindowTest {

    private static final long MS = 1_000_000L; // nanoseconds in one millisecond

    /** A camera that does nothing (the window tests never ask it for frames). */
    private static final AprilTagCamera NO_CAMERA = new AprilTagCamera() {
        public void start() { }
        public void stop() { }
        public List<TagObservation> getLatestObservations() { return Collections.emptyList(); }
    };

    private static AprilTagDetectionAction newAction() {
        // Robot near both Cells, so "no tags during a look" counts (AprilTagConfig.HIVE_NO_TAGS_MAX_DIST_MM).
        SharedData.setOdometryWheelIMUPosition(new Position(1456.92, 1800, 0));
        return new AprilTagDetectionAction(null, null, AllianceColor.RED, NO_CAMERA);
    }

    private static HiveTagLocalizer.Fix fix(double x, double y, HiveTagLocalizer.Cell upCell, boolean tipping) {
        return new HiveTagLocalizer.Fix(new Point(x, y), upCell, tipping, 4);
    }

    @Test
    public void threeAgreeingFrames_giveTheUpCell() {
        AprilTagDetectionAction action = newAction();
        Position odometry = new Position(0, 0, 0);
        for (int i = 0; i < 3; i++) action.addToWindow(fix(0, 0, HiveTagLocalizer.Cell.A, false), true, i * 30 * MS, odometry);

        assertEquals(HiveTagLocalizer.Cell.A, action.windowUpCell(100 * MS));
    }

    @Test
    public void oldFrames_dropOutOfTheWindow() {
        AprilTagDetectionAction action = newAction();
        Position odometry = new Position(0, 0, 0);
        for (int i = 0; i < 3; i++) action.addToWindow(fix(500, 500, HiveTagLocalizer.Cell.A, true), true, i * 30 * MS, odometry);
        assertTrue(action.windowTipping(100 * MS));
        assertNotNull(action.windowPosition(100 * MS, odometry));

        long muchLater = 2000 * MS; // the robot looked away for two seconds
        assertFalse(action.windowTipping(muchLater));
        assertNull(action.windowPosition(muchLater, odometry));
        assertNull(action.windowUpCell(muchLater));
    }

    @Test
    public void positionFollowsOdometry_whileDriving() {
        AprilTagDetectionAction action = newAction();
        // Both frames say odometry is 100 mm short in x (camera 1000, odometry 900, then camera 1100, odometry 1000).
        action.addToWindow(fix(1000, 2000, null, false), true, 0, new Position(900, 2000, 0));
        action.addToWindow(fix(1100, 2000, null, false), true, 20 * MS, new Position(1000, 2000, 0));

        // Robot has driven on: odometry now says 1200. The fix should be 1300, not the old average 1050.
        Position published = action.windowPosition(40 * MS, new Position(1200, 2000, 0.5));
        assertNotNull(published);
        assertEquals(1300, published.getX(), 0.001);
        assertEquals(2000, published.getY(), 0.001);
        assertEquals(0.5, published.getTheta(), 0.001); // heading stays from odometry
    }

    @Test
    public void odometryJump_clearsTheWindow() {
        AprilTagDetectionAction action = newAction();
        Position odometry = new Position(0, 0, 0);
        long now = System.nanoTime();
        for (int i = 0; i < 3; i++) action.addToWindow(fix(300, 0, null, false), true, now, odometry);
        assertNotNull(action.windowPosition(now, odometry));

        // A rezero applied the 300 mm offset: those frames would now count it a second time.
        org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData.noteOdometryJump();
        action.update();
        assertNull(action.windowPosition(now, new Position(300, 0, 0)));
    }

    // ---- Goal state (updateHiveState sets it on SharedData) ----

    private static final Position ODO = new Position(0, 0, 0);
    private static final HiveTagLocalizer.Cell A = HiveTagLocalizer.Cell.A;
    private static final HiveTagLocalizer.Cell B = HiveTagLocalizer.Cell.B;

    private static void frames(AprilTagDetectionAction action, HiveTagLocalizer.Cell upCell, boolean tipping, long... atNanos) {
        for (long t : atNanos) action.addToWindow(fix(0, 0, upCell, tipping), false, t, ODO);
    }

    @Before
    public void resetSharedHiveState() {
        SharedData.resetHiveState();
    }

    @Test
    public void agreeingFrames_setTheSeenCell() {
        AprilTagDetectionAction action = newAction();
        frames(action, A, false, 0, 30 * MS, 60 * MS);
        action.updateHiveState(60 * MS, true, true, false);

        assertEquals(A, SharedData.getHiveUpCell());
        assertEquals(SharedData.HiveUpCellSource.SEEN, SharedData.getHiveUpCellSource());
        assertFalse(SharedData.isHiveTipping());
        assertEquals(60 * MS, SharedData.getHiveReadingNanos());
    }

    @Test
    public void tipStart_upCellIsAlreadyWhereTheSwingEnds() {
        AprilTagDetectionAction action = newAction();
        frames(action, A, false, 0, 30 * MS, 60 * MS);
        action.updateHiveState(60 * MS, true, true, false);

        frames(action, null, true, 400 * MS, 430 * MS); // the A frames are too old by now
        action.updateHiveState(430 * MS, true, true, false);

        assertTrue(SharedData.isHiveTipping());
        assertEquals(B, SharedData.getHiveUpCell());
        assertEquals(SharedData.HiveUpCellSource.TIP, SharedData.getHiveUpCellSource());
        assertEquals("a tip is not a reading of the up Cell", 60 * MS, SharedData.getHiveReadingNanos());
    }

    @Test
    public void tipEndsUnseen_keepsTheDestination() {
        AprilTagDetectionAction action = newAction();
        SharedData.resetHiveState(A);
        frames(action, null, true, 0, 30 * MS);
        action.updateHiveState(30 * MS, true, true, false);

        action.updateHiveState(1000 * MS, true, false, false); // tipping frames aged out, nothing seen
        assertFalse(SharedData.isHiveTipping());
        assertEquals(B, SharedData.getHiveUpCell());
    }

    @Test
    public void falseTip_isCorrectedByTheNextSighting() {
        AprilTagDetectionAction action = newAction();
        SharedData.resetHiveState(A);
        frames(action, null, true, 0, 30 * MS);
        action.updateHiveState(30 * MS, true, true, false);
        assertEquals(B, SharedData.getHiveUpCell());

        frames(action, A, false, 500 * MS, 530 * MS, 560 * MS);
        action.updateHiveState(560 * MS, true, true, false);
        assertEquals(A, SharedData.getHiveUpCell());
        assertEquals(SharedData.HiveUpCellSource.SEEN, SharedData.getHiveUpCellSource());
    }

    @Test
    public void noTagsDuringALook_meansTheLookedAtCellIsDown() {
        AprilTagDetectionAction action = newAction();
        SharedData.resetHiveState(B);
        SharedData.startHiveLook(B);
        long lookStart = SharedData.getHiveLookStartNanos();

        action.updateHiveState(lookStart + 500 * MS, true, false, false);
        assertEquals("not quiet long enough yet", SharedData.HiveUpCellSource.ASSUMED, SharedData.getHiveUpCellSource());
        assertEquals(0, SharedData.getHiveReadingNanos());

        action.updateHiveState(lookStart + 1100 * MS, true, false, false);
        assertEquals(A, SharedData.getHiveUpCell());
        assertEquals(SharedData.HiveUpCellSource.NO_TAGS, SharedData.getHiveUpCellSource());
        assertTrue(SharedData.getHiveReadingNanos() > lookStart);
    }

    @Test
    public void noTagsFromTooFar_changesNothing() {
        AprilTagDetectionAction action = newAction();
        SharedData.resetHiveState(A);
        // The 2026-12-06 garden spot: 1.6 m from Cell A, where the camera saw no tags with A up.
        SharedData.setOdometryWheelIMUPosition(new Position(325, 3257, 0));
        SharedData.startHiveLook(A);
        long lookStart = SharedData.getHiveLookStartNanos();

        action.updateHiveState(lookStart + 3000 * MS, true, false, false);
        assertEquals(A, SharedData.getHiveUpCell());
        assertEquals(SharedData.HiveUpCellSource.ASSUMED, SharedData.getHiveUpCellSource());
    }

    @Test
    public void noTagsWithoutALook_changesNothing() {
        AprilTagDetectionAction action = newAction();
        SharedData.resetHiveState(B);

        action.updateHiveState(System.nanoTime() + 5000 * MS, true, false, false);
        assertEquals(B, SharedData.getHiveUpCell());
        assertEquals(SharedData.HiveUpCellSource.ASSUMED, SharedData.getHiveUpCellSource());
    }

    @Test
    public void turretMoving_restartsTheQuietTime() {
        AprilTagDetectionAction action = newAction();
        SharedData.resetHiveState(B);
        SharedData.startHiveLook(B);
        long lookStart = SharedData.getHiveLookStartNanos();

        action.updateHiveState(lookStart + 900 * MS, true, false, true); // still swinging onto the Cell
        action.updateHiveState(lookStart + 1500 * MS, true, false, false);
        assertEquals(SharedData.HiveUpCellSource.ASSUMED, SharedData.getHiveUpCellSource());
        action.updateHiveState(lookStart + 2000 * MS, true, false, false);
        assertEquals(SharedData.HiveUpCellSource.NO_TAGS, SharedData.getHiveUpCellSource());
    }

    @Test
    public void cameraWithoutFrameIds_neverReadsNoTags() {
        AprilTagDetectionAction action = newAction();
        SharedData.resetHiveState(B);
        SharedData.startHiveLook(B);
        long lookStart = SharedData.getHiveLookStartNanos();

        action.updateHiveState(lookStart + 3000 * MS, false, false, false); // could be a dead camera
        assertEquals(SharedData.HiveUpCellSource.ASSUMED, SharedData.getHiveUpCellSource());
    }
}
