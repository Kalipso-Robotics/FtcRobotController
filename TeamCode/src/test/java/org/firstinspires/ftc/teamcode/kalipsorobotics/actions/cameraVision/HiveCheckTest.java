package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveCheck.Decision;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.HiveTagLocalizer.Cell;
import org.junit.Test;

public class HiveCheckTest {

    private static final boolean ALIVE = true;
    private static final boolean DEAD = false;

    @Test
    public void nearCellSeenUp_shootsNear() {
        assertEquals(Decision.SHOOT_NEAR, HiveCheck.decide(Cell.B, Cell.B, false, 100, 0, ALIVE, Cell.A, 100));
    }

    @Test
    public void farCellSeenUp_crosses() {
        assertEquals(Decision.CROSS, HiveCheck.decide(Cell.B, Cell.A, false, 100, 0, ALIVE, Cell.B, 100));
    }

    @Test
    public void noTagsYet_waits() {
        assertEquals(Decision.WAIT, HiveCheck.decide(Cell.B, null, false, HiveCheck.NO_TAGS_MS - 1, 0, ALIVE, Cell.B, 500));
    }

    @Test
    public void cameraAliveButNoTags_nearCellIsDown_crosses() {
        // Even though we last believed the near Cell was up: no tags from a live camera beats an old belief.
        assertEquals(Decision.CROSS, HiveCheck.decide(Cell.B, null, false, HiveCheck.NO_TAGS_MS, 0, ALIVE, Cell.B, 1000));
    }

    @Test
    public void cameraDead_goesByLastKnown() {
        assertEquals(Decision.SHOOT_NEAR, HiveCheck.decide(Cell.B, null, false, HiveCheck.NO_TAGS_MS, 0, DEAD, Cell.B, 1000));
        assertEquals(Decision.CROSS, HiveCheck.decide(Cell.B, null, false, HiveCheck.NO_TAGS_MS, 0, DEAD, Cell.A, 1000));
    }

    @Test
    public void tipping_waitsForTheSwingToFinish() {
        assertEquals(Decision.WAIT, HiveCheck.decide(Cell.A, null, true, 0, HiveCheck.TIP_SETTLE_MS - 1, ALIVE, Cell.A, 500));
    }

    @Test
    public void stillTippingAfterSettleTime_usesTheOppositeOfTheLastUpCell() {
        // Near Cell A was up and the Hive is swinging: A is going down, so cross to B.
        assertEquals(Decision.CROSS, HiveCheck.decide(Cell.A, null, true, 0, HiveCheck.TIP_SETTLE_MS, ALIVE, Cell.A, 1600));
        // Far Cell B was up and the Hive is swinging: our near Cell A is coming up, shoot it.
        assertEquals(Decision.SHOOT_NEAR, HiveCheck.decide(Cell.A, null, true, 0, HiveCheck.TIP_SETTLE_MS, ALIVE, Cell.B, 1600));
    }

    @Test
    public void tippingBeatsAFreshReading() {
        // A reading during a swing is not trusted (the caller also resets the look start while tipping).
        assertEquals(Decision.WAIT, HiveCheck.decide(Cell.A, Cell.A, true, 0, 10, ALIVE, Cell.A, 500));
    }

    @Test
    public void lookTimeCap_alwaysDecides() {
        assertEquals(Decision.SHOOT_NEAR, HiveCheck.decide(Cell.A, null, false, 0, 0, ALIVE, Cell.A, HiveCheck.LOOK_MAX_MS));
        assertEquals(Decision.CROSS, HiveCheck.decide(Cell.A, null, true, 0, 0, ALIVE, Cell.A, HiveCheck.LOOK_MAX_MS));
    }

    @Test
    public void farLook_onlyWaitsOutASwing() {
        assertTrue(HiveCheck.farLookDone(false, 0, 0));
        assertFalse(HiveCheck.farLookDone(true, 100, 100));
        assertTrue(HiveCheck.farLookDone(true, HiveCheck.TIP_SETTLE_MS, HiveCheck.TIP_SETTLE_MS));
        assertTrue(HiveCheck.farLookDone(true, 0, HiveCheck.LOOK_MAX_MS));
    }
}
