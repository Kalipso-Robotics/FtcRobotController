package org.firstinspires.ftc.teamcode.kalipsorobotics.utilities;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.HubImu;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.OctoImu;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.OctoLocalizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.PodCounts;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;

/** Raw sensor layer (spec 004): never null, immutable, same-read seq, reset to EMPTY. */
public class SharedDataRawSensorsTest {

    @Before
    public void reset() {
        SharedData.resetRawSensors();
    }

    @After
    public void restore() {
        SharedData.resetRawSensors();
    }

    private static PodCounts pods(long seq) {
        return new PodCounts(seq, seq * 1000, true, (int) seq * 10, (int) seq * 20, (int) seq * 30);
    }

    private static OctoImu imu(long seq) {
        return new OctoImu(seq, seq * 1000, true, seq * 0.1, seq * 0.01);
    }

    private static OctoLocalizer loc(long seq) {
        return new OctoLocalizer(seq, seq * 1000, true, OctoQuad.LocalizerStatus.RUNNING,
                (int) seq, (int) seq * 2, (int) seq * 3, (int) seq * 4);
    }

    private static HubImu hub(long seq) {
        return new HubImu(seq, seq * 1000 + 500, true, seq * 0.2, seq * 0.02);
    }

    private static void publishBoardRead(long seq) {
        SharedData.setPodCounts(pods(seq));
        SharedData.setOctoImu(imu(seq));
        SharedData.setOctoLocalizer(loc(seq));
    }

    private static void assertAllEmpty() {
        assertSame(PodCounts.EMPTY, SharedData.getPodCounts());
        assertSame(OctoImu.EMPTY, SharedData.getOctoImu());
        assertSame(OctoLocalizer.EMPTY, SharedData.getOctoLocalizer());
        assertSame(HubImu.EMPTY, SharedData.getHubImu());
    }

    // ---- US1 ----

    @Test
    public void emptyBeforeFirstPublish() {
        assertAllEmpty();
        assertFalse(SharedData.getPodCounts().valid);
        assertEquals(0, SharedData.getPodCounts().seq);
        assertFalse(SharedData.getOctoImu().valid);
        assertEquals(0, SharedData.getOctoImu().seq);
        assertFalse(SharedData.getOctoLocalizer().valid);
        assertEquals(0, SharedData.getOctoLocalizer().seq);
        assertEquals(OctoQuad.LocalizerStatus.NOT_INITIALIZED, SharedData.getOctoLocalizer().status);
        assertFalse(SharedData.getHubImu().valid);
        assertEquals(0, SharedData.getHubImu().seq);
    }

    @Test
    public void heldSampleUnchangedAfterNewerPublish() {
        SharedData.setPodCounts(pods(1));
        PodCounts heldPods = SharedData.getPodCounts();
        SharedData.setPodCounts(pods(2));
        assertEquals(1, heldPods.seq);
        assertEquals(10, heldPods.x);
        assertEquals(20, heldPods.y);
        assertEquals(30, heldPods.x2);
        assertEquals(2, SharedData.getPodCounts().seq);

        SharedData.setOctoImu(imu(1));
        OctoImu heldImu = SharedData.getOctoImu();
        SharedData.setOctoImu(imu(2));
        assertEquals(1, heldImu.seq);
        assertEquals(0.1, heldImu.headingRad, 0);
        assertEquals(2, SharedData.getOctoImu().seq);

        SharedData.setOctoLocalizer(loc(1));
        OctoLocalizer heldLoc = SharedData.getOctoLocalizer();
        SharedData.setOctoLocalizer(loc(2));
        assertEquals(1, heldLoc.seq);
        assertEquals(1, heldLoc.xMm);
        assertEquals(2, heldLoc.yMm);
        assertEquals(2, SharedData.getOctoLocalizer().seq);

        SharedData.setHubImu(hub(1));
        HubImu heldHub = SharedData.getHubImu();
        SharedData.setHubImu(hub(2));
        assertEquals(1, heldHub.seq);
        assertEquals(0.2, heldHub.yawRad, 0);
        assertEquals(2, SharedData.getHubImu().seq);
    }

    @Test
    public void allSampleClassesAndFieldsFinal() {
        Class<?>[] classes = {PodCounts.class, OctoImu.class, OctoLocalizer.class, HubImu.class};
        assertEquals("one sample class per slot", 4, RawSensors.class.getDeclaredClasses().length);
        for (Class<?> c : classes) {
            assertTrue(c.getSimpleName() + " must be final", Modifier.isFinal(c.getModifiers()));
            for (Field f : c.getDeclaredFields()) {
                if (Modifier.isStatic(f.getModifiers()) || f.isSynthetic()) continue;
                assertTrue(c.getSimpleName() + "." + f.getName() + " must be final",
                        Modifier.isFinal(f.getModifiers()));
            }
        }
    }

    @Test(expected = NullPointerException.class)
    public void setPodCountsRejectsNull() {
        SharedData.setPodCounts(null);
    }

    @Test(expected = NullPointerException.class)
    public void setOctoImuRejectsNull() {
        SharedData.setOctoImu(null);
    }

    @Test(expected = NullPointerException.class)
    public void setOctoLocalizerRejectsNull() {
        SharedData.setOctoLocalizer(null);
    }

    @Test(expected = NullPointerException.class)
    public void setHubImuRejectsNull() {
        SharedData.setHubImu(null);
    }

    // ---- US2: same-read seq ----

    @Test
    public void boardSlotsShareSeqPerRead() {
        publishBoardRead(7);
        assertEquals(7, SharedData.getPodCounts().seq);
        assertEquals(7, SharedData.getOctoImu().seq);
        assertEquals(7, SharedData.getOctoLocalizer().seq);
        assertEquals(SharedData.getPodCounts().tNanos, SharedData.getOctoImu().tNanos);
        assertEquals(SharedData.getPodCounts().tNanos, SharedData.getOctoLocalizer().tNanos);

        publishBoardRead(8);
        assertEquals(8, SharedData.getPodCounts().seq);
        assertEquals(8, SharedData.getOctoImu().seq);
        assertEquals(8, SharedData.getOctoLocalizer().seq);
    }

    @Test
    public void detectsReadInProgress() {
        publishBoardRead(8);
        SharedData.setPodCounts(pods(9)); // producer mid-publish
        assertNotEquals("mismatched seq = read again", SharedData.getPodCounts().seq, SharedData.getOctoImu().seq);
    }

    @Test
    public void hubImuSeqIndependent() {
        publishBoardRead(3);
        SharedData.setHubImu(hub(1));
        assertEquals(3, SharedData.getPodCounts().seq);
        assertEquals(3, SharedData.getOctoImu().seq);
        assertEquals(3, SharedData.getOctoLocalizer().seq);
        assertEquals(1, SharedData.getHubImu().seq);
    }

    // ---- US3: reset ----

    @Test
    public void resetClearsAllFour() {
        publishBoardRead(5);
        SharedData.setHubImu(hub(5));
        SharedData.resetRawSensors();
        assertAllEmpty();
    }
}
