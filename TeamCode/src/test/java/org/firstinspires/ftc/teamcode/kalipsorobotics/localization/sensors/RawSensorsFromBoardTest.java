package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.HubImu;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.OctoImu;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.OctoLocalizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.PodCounts;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.OctoConfig;
import org.junit.Test;

/** Spec 005: board blocks -> raw samples. Raw means raw; validity per block; ports from OctoConfig. */
public class RawSensorsFromBoardTest {

    private static OctoQuad.EncoderDataBlock encoders(boolean crcOk) {
        OctoQuad.EncoderDataBlock e = new OctoQuad.EncoderDataBlock();
        for (int i = 0; i < e.positions.length; i++) {
            e.positions[i] = 1000 * (i + 1) * (i % 2 == 0 ? 1 : -1); // distinct per port
        }
        e.crcOk = crcOk;
        return e;
    }

    private static OctoQuad.LocalizerDataBlock localizer(boolean crcOk, OctoQuad.LocalizerStatus status) {
        OctoQuad.LocalizerDataBlock l = new OctoQuad.LocalizerDataBlock();
        l.crcOk = crcOk;
        l.localizerStatus = status;
        l.heading_rad = -1.25f;
        l.velHeading_radS = 0.5f;
        l.posX_mm = (short) -1234;
        l.posY_mm = (short) 567;
        l.velX_mmS = (short) -89;
        l.velY_mmS = (short) 12;
        return l;
    }

    @Test
    public void goodReadMapsPortsFromOctoConfig() {
        OctoQuad.EncoderDataBlock e = encoders(true);
        PodCounts p = PodCounts.from(e, 7, 7000);
        assertTrue(p.valid);
        assertEquals(e.positions[OctoConfig.CH_X], p.x);
        assertEquals(e.positions[OctoConfig.CH_Y], p.y);
        assertEquals(e.positions[OctoConfig.CH_X2], p.x2);
        assertEquals(7, p.seq);
        assertEquals(7000, p.tNanos);
    }

    @Test
    public void goodReadCopiesLocalizerUnchanged() {
        OctoQuad.LocalizerDataBlock l = localizer(true, OctoQuad.LocalizerStatus.RUNNING);
        OctoImu imu = OctoImu.from(l, 3, 300);
        OctoLocalizer loc = OctoLocalizer.from(l, 3, 300);

        assertTrue(imu.valid);
        assertEquals(-1.25, imu.headingRad, 0);
        assertEquals(0.5, imu.turnRateRadS, 0);
        assertEquals(3, imu.seq);
        assertEquals(300, imu.tNanos);

        assertTrue(loc.valid);
        assertEquals(OctoQuad.LocalizerStatus.RUNNING, loc.status);
        assertEquals(-1234, loc.xMm);
        assertEquals(567, loc.yMm);
        assertEquals(-89, loc.vxMmS);
        assertEquals(12, loc.vyMmS);
        assertEquals(3, loc.seq);
        assertEquals(300, loc.tNanos);
    }

    @Test
    public void encoderCrcBadOnlyInvalidatesPods() {
        assertFalse(PodCounts.from(encoders(false), 1, 1).valid);
        OctoQuad.LocalizerDataBlock l = localizer(true, OctoQuad.LocalizerStatus.RUNNING);
        assertTrue(OctoImu.from(l, 1, 1).valid);
        assertTrue(OctoLocalizer.from(l, 1, 1).valid);
    }

    @Test
    public void localizerCrcBadInvalidatesBothLocalizerSamplesNotPods() {
        OctoQuad.LocalizerDataBlock l = localizer(false, OctoQuad.LocalizerStatus.RUNNING);
        assertFalse(OctoImu.from(l, 1, 1).valid);
        assertFalse(OctoLocalizer.from(l, 1, 1).valid);
        assertTrue(PodCounts.from(encoders(true), 1, 1).valid);
    }

    @Test
    public void notRunningIsInvalidAndStatusCopied() {
        OctoQuad.LocalizerDataBlock l = localizer(true, OctoQuad.LocalizerStatus.WARMING_UP_IMU);
        assertFalse(OctoImu.from(l, 1, 1).valid);
        OctoLocalizer loc = OctoLocalizer.from(l, 1, 1);
        assertFalse(loc.valid);
        assertEquals(OctoQuad.LocalizerStatus.WARMING_UP_IMU, loc.status);
    }

    @Test
    public void nullStatusBecomesNotInitialized() {
        OctoQuad.LocalizerDataBlock l = localizer(true, null);
        OctoLocalizer loc = OctoLocalizer.from(l, 1, 1);
        assertFalse(loc.valid);
        assertEquals(OctoQuad.LocalizerStatus.NOT_INITIALIZED, loc.status);
        assertFalse(OctoImu.from(l, 1, 1).valid);
    }

    @Test
    public void hubImuValidOnlyWhenFinite() {
        HubImu ok = HubImu.of(4, 400, 0.3, -0.2);
        assertTrue(ok.valid);
        assertEquals(0.3, ok.yawRad, 0);
        assertEquals(-0.2, ok.yawRateRadS, 0);
        assertEquals(4, ok.seq);
        assertEquals(400, ok.tNanos);
        assertFalse(HubImu.of(1, 1, Double.NaN, 0).valid);
        assertFalse(HubImu.of(1, 1, 0, Double.POSITIVE_INFINITY).valid);
    }
}
