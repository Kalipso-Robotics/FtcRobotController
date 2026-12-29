package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.odometry;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.junit.After;
import org.junit.Test;

import java.lang.reflect.Proxy;

import static org.junit.Assert.assertEquals;

/** The pose autos and TeleOp read from SharedData is WheelAndHeadingVote's, not the board's own. Fake board. */
public class OctoQuadOdoTest {
    private static final double SIGN = OctoConfig.MIRROR_BOARD_FRAME ? -1 : 1;

    private double forwardMm, headingDeg;
    private boolean podsOk = true;

    private final OctoQuad board = (OctoQuad) Proxy.newProxyInstance(OctoQuad.class.getClassLoader(),
            new Class<?>[]{OctoQuad.class}, (proxy, method, args) -> {
                switch (method.getName()) {
                    case "getLocalizerStatus": return OctoQuad.LocalizerStatus.RUNNING;
                    case "readLocalizerDataAndAllEncoderData":
                        OctoQuad.LocalizerDataBlock l = (OctoQuad.LocalizerDataBlock) args[0];
                        OctoQuad.EncoderDataBlock e = (OctoQuad.EncoderDataBlock) args[1];
                        l.crcOk = true;
                        l.localizerStatus = OctoQuad.LocalizerStatus.RUNNING;
                        l.heading_rad = (float) (SIGN * Math.toRadians(headingDeg));
                        l.posX_mm = 9999; // the board's own x/y must not reach the pose
                        l.posY_mm = 9999;
                        e.crcOk = podsOk;
                        e.positions[OctoConfig.CH_X] = (int) Math.round(forwardMm * OctoConfig.COUNTS_PER_MM_X);
                        e.positions[OctoConfig.CH_X2] = (int) Math.round(forwardMm * OctoConfig.COUNTS_PER_MM_X2);
                        return null;
                    default: return null;
                }
            });

    private static final class Running extends LinearOpMode {
        @Override public void runOpMode() {}
    }

    private OctoQuadOdo start(Position at) throws Exception {
        HardwareMap map = new HardwareMap(null, null) {
            @Override public <T> T get(Class<? extends T> type, String name) {
                return type.cast(board);
            }
        };
        Running opMode = new Running();
        java.lang.reflect.Field f = null;
        for (Class<?> c = opMode.getClass(); f == null; c = c.getSuperclass()) {
            try { f = c.getDeclaredField("isStarted"); } catch (NoSuchFieldException e) { /* look higher */ }
        }
        f.setAccessible(true);
        f.set(opMode, true);
        SharedData.resetRawSensors();
        OctoQuadOdo.setInstanceNull();
        OctoQuadOdo odo = OctoQuadOdo.getInstance(new OpModeUtilities(map, opMode, null), at);
        odo.setComparer(null);
        odo.setHubImu(null); // the hub gave no data all run
        return odo;
    }

    @After
    public void clean() {
        OctoQuadOdo.setInstanceNull();
        SharedData.resetRawSensors();
        SharedData.resetOdometryWheelIMUPosition();
    }

    private static void assertShared(double x, double y, double deg) {
        Position p = SharedData.getOdometryWheelIMUPosition();
        assertEquals("x", x, p.getX(), 0.1);
        assertEquals("y", y, p.getY(), 0.1);
        assertEquals("deg", deg, Math.toDegrees(p.getTheta()), 0.01);
    }

    @Test
    public void podsAndGyroLandInSharedData_fromTheStartPose() throws Exception {
        OctoQuadOdo odo = start(new Position(1000, 500, Math.toRadians(90)));
        assertShared(1000, 500, 90);
        forwardMm = 100;
        odo.updateAll();
        assertShared(1000, 600, 90); // facing +y
        forwardMm = 150;
        podsOk = false;
        odo.updateAll();
        assertShared(1000, 600, 90); // bad read: holds
        podsOk = true;
        odo.updateAll();
        assertShared(1000, 650, 90); // and catches up
        assertEquals(RawSensors.HubImu.EMPTY, SharedData.getHubImu());
    }

    @Test
    public void rezeroIsKept_andTheNextStepsAddToIt() throws Exception {
        OctoQuadOdo odo = start(new Position(0, 0, 0));
        forwardMm = 100;
        odo.updateAll();
        SharedData.setOdometryWheelIMUPosition(new Position(278, 188, 0));
        forwardMm = 130;
        odo.updateAll();
        assertShared(308, 188, 0);
    }
}
