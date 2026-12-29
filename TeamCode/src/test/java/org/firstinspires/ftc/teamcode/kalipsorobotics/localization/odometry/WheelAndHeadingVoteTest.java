package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.odometry;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** What OdometryComparerTest can't see: seeding, invalid reads and a new OpMode. */
public class WheelAndHeadingVoteTest {
    private static final double SIGN = OctoConfig.MIRROR_BOARD_FRAME ? -1 : 1;
    private final WheelAndHeadingVote m = new WheelAndHeadingVote();
    private long seq;

    /** Driven straight this far (mm), facing headingDeg by the gyro and hubDeg by the hub. */
    private boolean read(boolean valid, double mm, double headingDeg, double hubDeg) {
        long t = ++seq * 10_000_000L;
        return m.update(new RawSensors.PodCounts(seq, t, valid, (int) Math.round(mm * OctoConfig.COUNTS_PER_MM_X), 0,
                        (int) Math.round(mm * OctoConfig.COUNTS_PER_MM_X2)),
                new RawSensors.OctoImu(seq, t, valid, SIGN * Math.toRadians(headingDeg), 0),
                RawSensors.HubImu.of(seq, t, -Math.toRadians(hubDeg) * WheelAndHeadingVote.HUB_IMU_HEADING_SCALAR, 0));
    }

    @Test
    public void firstReadOnlySeeds_thenSteps() {
        assertFalse(read(true, 500, 0, 0));
        assertTrue(read(true, 510, 0, 0));
        assertEquals(10, m.move(m.dTheta())[0], 0.1);
    }

    @Test
    public void invalidRead_isCaughtUpByTheNextOne() {
        read(true, 0, 0, 0);
        assertFalse(read(false, 10, 0, 0));
        assertTrue(read(true, 20, 0, 0));
        assertEquals(20, m.move(m.dTheta())[0], 0.1);
    }

    @Test
    public void newOpMode_keepsPodsAndGyro_ignoresTheHubYawReset() {
        read(true, 0, 0, 90);
        read(true, 0, 0, 90);
        m.restartHub();
        assertTrue(read(true, 30, 1, 0)); // moved between the OpModes, and the hub's yaw went back to 0
        assertEquals(30, m.move(m.dTheta())[0], 0.1);
        assertEquals(1, Math.toDegrees(m.dTheta()), 1e-6);
        assertEquals(0, m.dHub(), 1e-9);
        assertEquals('o', m.source());
    }
}
