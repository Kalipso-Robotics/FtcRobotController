package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.SignCheck.Latch;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.OctoImu;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.PodCounts;
import org.junit.Before;
import org.junit.Test;

/** Spec 006 T014: sign and wiring latches (research R7). Read-only: never touches the board. */
public class SignCheckTest {

    static final double C = CalibrationMath.SPEC_CPM; // counts per mm used for gesture distances

    SignCheck s;

    static PodCounts pods(double xMm, double yMm, double x2Mm) {
        return new PodCounts(1, 0, true, (int) Math.round(xMm * C), (int) Math.round(yMm * C), (int) Math.round(x2Mm * C));
    }

    static OctoImu imu(double deg) { return new OctoImu(1, 0, true, Math.toRadians(deg), 0); }

    @Before
    public void setUp() {
        s = new SignCheck();
        s.rezero(pods(0, 0, 0), imu(0));
    }

    @Test
    public void correctGesturesLatchOk() {
        s.update(pods(60, 0, 60), imu(1)); // below 100 mm: nothing yet
        assertEquals(Latch.UNSEEN, s.forward());
        s.update(pods(120, 0, 118), imu(1));
        assertEquals(Latch.OK, s.forward());
        assertEquals(Latch.OK, s.x());
        assertEquals(Latch.OK, s.x2());

        s.rezero(pods(120, 0, 118), imu(1));
        s.update(pods(120, 0, 118), imu(50));
        assertEquals(Latch.OK, s.turnLeft());
        assertEquals(Latch.OK, s.imu());

        s.rezero(pods(120, 0, 118), imu(50));
        s.update(pods(125, 110, 121), imu(52));
        assertEquals(Latch.OK, s.slideLeft());
        assertEquals(Latch.OK, s.y());
        assertFalse(s.anyReversed());
        assertTrue(s.allSeen());
    }

    @Test
    public void reversedXNamesInvertX() {
        s.update(pods(-120, 0, 120), imu(0));
        assertEquals(Latch.REVERSED, s.forward());
        assertEquals(Latch.REVERSED, s.x());
        assertEquals(Latch.OK, s.x2());
        assertTrue(s.blame().contains("INVERT_X"));
        assertFalse(s.blame().contains("INVERT_X2"));
        assertTrue(s.anyReversed());
    }

    @Test
    public void reversedX2NamesInvertX2() {
        s.update(pods(120, 0, -120), imu(0));
        assertEquals(Latch.REVERSED, s.x2());
        assertTrue(s.blame().contains("INVERT_X2"));
    }

    @Test
    public void reversedYNamesInvertY() {
        s.update(pods(0, -120, 0), imu(0));
        assertEquals(Latch.REVERSED, s.y());
        assertTrue(s.blame().contains("INVERT_Y"));
    }

    @Test
    public void reversedImuNamed() {
        s.update(pods(0, 0, 0), imu(-50));
        assertEquals(Latch.REVERSED, s.imu());
        assertTrue(s.blame().contains("IMU / board frame"));
    }

    @Test
    public void twistDuringForwardDoesNotLatch() {
        s.update(pods(150, 0, 150), imu(12));
        assertEquals(Latch.UNSEEN, s.forward());
    }

    @Test
    public void slideWithForwardMotionDoesNotLatch() {
        s.update(pods(60, 150, 60), imu(0));
        assertEquals(Latch.UNSEEN, s.slideLeft());
    }

    @Test
    public void latchesSurviveRezeroAndNeverFlip() {
        s.update(pods(120, 0, 120), imu(0));
        assertEquals(Latch.OK, s.forward());
        s.rezero(pods(120, 0, 120), imu(0));
        s.update(pods(0, 0, 0), imu(0)); // pushed back: -120 would look reversed
        assertEquals(Latch.OK, s.forward());
    }

    @Test
    public void updateBeforeRezeroIsIgnored() {
        SignCheck fresh = new SignCheck();
        fresh.update(pods(500, 500, 500), imu(90));
        assertEquals(Latch.UNSEEN, fresh.forward());
        assertEquals(Latch.UNSEEN, fresh.turnLeft());
    }
}
