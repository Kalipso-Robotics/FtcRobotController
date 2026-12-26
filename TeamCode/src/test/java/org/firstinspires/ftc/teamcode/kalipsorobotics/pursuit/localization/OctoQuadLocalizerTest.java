package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization;

import static org.junit.Assert.assertEquals;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad.LocalizerStatus;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.time.FakeClock;

import org.junit.Test;

import java.lang.reflect.Proxy;

public class OctoQuadLocalizerTest {
    private final OctoQuad.LocalizerDataBlock board = new OctoQuad.LocalizerDataBlock();
    private final OctoQuad octoQuad = (OctoQuad) Proxy.newProxyInstance(
            OctoQuad.class.getClassLoader(), new Class<?>[]{OctoQuad.class}, (proxy, method, args) -> {
                OctoQuad.LocalizerDataBlock out = (OctoQuad.LocalizerDataBlock) args[0];
                out.crcOk = board.crcOk;
                out.localizerStatus = board.localizerStatus;
                out.posX_mm = board.posX_mm;
                out.posY_mm = board.posY_mm;
                out.heading_rad = board.heading_rad;
                return null;
            });
    private final FakeClock clock = new FakeClock();
    private final OctoQuadLocalizer localizer = new OctoQuadLocalizer(octoQuad, clock);

    private void read(LocalizerStatus status, boolean crcOk, double xMm, double yMm, double heading) {
        board.localizerStatus = status;
        board.crcOk = crcOk;
        board.posX_mm = (short) xMm;
        board.posY_mm = (short) yMm;
        board.heading_rad = (float) heading;
        clock.advanceMillis(10);
        localizer.update();
    }

    private void assertPose(double x, double y, double heading) {
        assertEquals(x, localizer.pose().x, 1e-6);
        assertEquals(y, localizer.pose().y, 1e-6);
        assertEquals(heading, localizer.pose().heading, 1e-6);
    }

    @Test
    public void setPoseTurnsTheBoardsAxesOntoTheField() {
        read(LocalizerStatus.RUNNING, true, 508, 254, 3);
        localizer.setPose(new Pose2d(50, 20, 3 + Math.PI / 2));
        // As if the board wraps its heading past half a turn.
        read(LocalizerStatus.RUNNING, true, 762, 254, 3.5 - 2 * Math.PI);
        assertPose(50, 30, 3.5 + Math.PI / 2);
    }

    @Test
    public void corruptDataDoesNotMoveTheRobot() {
        read(LocalizerStatus.RUNNING, true, 0, 0, 0);
        read(LocalizerStatus.RUNNING, true, 254, 0, 0);
        double speed = localizer.fieldVelocity().vx;
        read(LocalizerStatus.INVALID, false, 9000, -9000, 2);
        assertPose(10, 0, 0);
        assertEquals(speed, localizer.fieldVelocity().vx, 0);
        read(LocalizerStatus.RUNNING, true, 508, 0, 0);
        assertPose(20, 0, 0);
    }

    @Test
    public void resettingTheBoardDoesNotMoveTheRobot() {
        read(LocalizerStatus.RUNNING, true, 254, 0, 1);
        localizer.setPose(new Pose2d(70, 70, 0));
        read(LocalizerStatus.CALIBRATING_IMU, true, 0, 0, 0);
        read(LocalizerStatus.RUNNING, true, 0, 0, 0);
        read(LocalizerStatus.RUNNING, true, 0, 127, 0);
        assertPose(70, 75, 0);
    }

    @Test
    public void wholeMillimetersBarelyDisturbTheVelocity() {
        double inchesPerSecond = 33.3;
        for (int i = 0; i < 200; i++) {
            read(LocalizerStatus.RUNNING, true, inchesPerSecond * 25.4 * i * 0.01, 0, 0);
            if (i > 20) assertEquals(inchesPerSecond, localizer.fieldVelocity().vx, 2.6);
        }
    }
}
