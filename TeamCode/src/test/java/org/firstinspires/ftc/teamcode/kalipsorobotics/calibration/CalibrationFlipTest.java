package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;

import org.firstinspires.ftc.teamcode.kalipsorobotics.calibration.CalibrationMath.FlipResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.OctoLocalizer;
import org.junit.Test;

/**
 * Spec 006 T021 (US7, FR-021/FR-022): TCP offsets from a 180 deg flip in a footprint outline.
 *
 * Forward model of the board, BOARD frame (x fwd, y left, CCW+), per OctoConfig's settled sign rule
 * "offset = -(pod position)": the board reports the point t = P + offset (body frame, relative to the
 * true footprint centre), so a correct offset (= -P) reports the centre itself. World position is
 * C + R(theta) t, rounded to whole mm like the board.
 */
public class CalibrationFlipTest {

    static final double PX = 36.1, PY = -76.0;   // pod crossing point relative to the footprint centre
    static final double CX = 812.0, CY = -233.0; // footprint centre, board world frame (arbitrary)

    static OctoLocalizer board(double theta, double offX, double offY) {
        double tx = PX + offX, ty = PY + offY;
        double c = Math.cos(theta), s = Math.sin(theta);
        int x = (int) Math.round(CX + c * tx - s * ty);
        int y = (int) Math.round(CY + s * tx + c * ty);
        return new OctoLocalizer(1, 0, true, OctoQuad.LocalizerStatus.RUNNING, x, y, 0, 0);
    }

    static FlipResult flip(double th0, double th1, double offX, double offY) {
        return CalibrationMath.evaluateFlip(board(th0, offX, offY), th0, board(th1, offX, offY), th1, th1 - th0, offX, offY);
    }

    @Test
    public void wrongOffsetRecoversTruePodPosition_ccw() {
        double th0 = 0.7, th1 = th0 + Math.PI + Math.toRadians(1);
        FlipResult r = flip(th0, th1, -29.0, 76.3);
        assertTrue(r.reasons.toString(), r.accepted);
        assertEquals(-PX, r.tcpX, 0.5);
        assertEquals(-PY, r.tcpY, 0.5);
    }

    @Test
    public void wrongOffsetRecoversTruePodPosition_cw() {
        double th0 = -2.1, th1 = th0 - Math.PI - Math.toRadians(1.5);
        FlipResult r = flip(th0, th1, 0, 0);
        assertTrue(r.reasons.toString(), r.accepted);
        assertEquals(-PX, r.tcpX, 0.5);
        assertEquals(-PY, r.tcpY, 0.5);
    }

    @Test
    public void correctOffsetGivesZeroCorrection() {
        FlipResult r = flip(0.3, 0.3 + Math.PI, -PX, -PY);
        assertTrue(r.accepted);
        assertEquals(0, r.ex, 0.5);
        assertEquals(0, r.ey, 0.5);
        assertEquals(-PX, r.tcpX, 0.5);
    }

    @Test
    public void notAFlipRejected() {
        FlipResult r = flip(0, Math.PI + Math.toRadians(3), -29, 76.3);
        assertFalse(r.accepted);
        assertTrue(r.reasons.contains("not a 180 flip: re-seat"));
    }

    @Test
    public void hugeCorrectionRejected() {
        FlipResult r = flip(0, Math.PI, -PX + 150, -PY);
        assertFalse(r.accepted);
        assertTrue(r.reasons.contains("check outline or offsets"));
    }

    @Test
    public void invalidSampleRejected() {
        OctoLocalizer bad = new OctoLocalizer(1, 0, false, OctoQuad.LocalizerStatus.RUNNING, 0, 0, 0, 0);
        FlipResult r = CalibrationMath.evaluateFlip(board(0, 0, 0), 0, bad, Math.PI, Math.PI, 0, 0);
        assertFalse(r.accepted);
        assertTrue(r.reasons.contains("invalid sample"));
        assertTrue(CalibrationMath.evaluateFlip(OctoLocalizer.EMPTY, 0, board(Math.PI, 0, 0), Math.PI, Math.PI, 0, 0)
                .reasons.contains("invalid sample"));
    }

    @Test
    public void oneAndAHalfTurnsIsNotAFlip() {
        FlipResult r = CalibrationMath.evaluateFlip(board(0, -29, 76.3), 0, board(Math.PI, -29, 76.3), Math.PI,
                3 * Math.PI, -29, 76.3);
        assertTrue(r.reasons.contains("not a 180 flip: re-seat"));
    }
}
