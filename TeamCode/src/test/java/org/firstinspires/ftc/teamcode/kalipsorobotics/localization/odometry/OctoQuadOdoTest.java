package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.odometry;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OdometryConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.PosePredictor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.junit.After;
import org.junit.Test;

import java.lang.reflect.Proxy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;

/** The pose autos and TeleOp read from SharedData is WheelAndHeadingVote's, not the board's own. Fake board. */
public class OctoQuadOdoTest {
    private static final double SIGN = OctoConfig.MIRROR_BOARD_FRAME ? -1 : 1;

    private double forwardMm, headingDeg;
    private boolean podsOk = true;
    private double rightMmS, leftMmS, backMmS; // pod velocities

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
                        double s = OctoConfig.VELOCITY_INTERVAL_MS / 1000.0;
                        e.velocities[OctoConfig.CH_X] = (short) Math.round(rightMmS * s * OctoConfig.COUNTS_PER_MM_X);
                        e.velocities[OctoConfig.CH_X2] = (short) Math.round(leftMmS * s * OctoConfig.COUNTS_PER_MM_X2);
                        e.velocities[OctoConfig.CH_Y] = (short) Math.round(SIGN * backMmS * s * OctoConfig.COUNTS_PER_MM_Y);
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

    private final boolean savedPredict = OdometryConfig.USE_PREDICTED_POSE;

    @After
    public void clean() {
        OdometryConfig.USE_PREDICTED_POSE = savedPredict;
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

    /** The board's pod velocities, in the field frame: right from the first step, and a rezero is not driving. */
    @Test
    public void shotMotionIsTheBoardsVelocityInTheFieldFrame() throws Exception {
        OctoQuadOdo odo = start(new Position(1000, 500, Math.toRadians(90))); // facing +y, so right is -x
        rightMmS = leftMmS = 800;
        backMmS = 300;
        odo.updateAll();
        SharedData.setOdometryWheelIMUPosition(new Position(0, 0, Math.toRadians(90)));
        odo.updateAll();
        PositionHistory.Motion m = SharedData.getShotMotion();
        assertEquals(-0.3, m.vx, 0.005);
        assertEquals(0.8, m.vy, 0.005);
        assertEquals(0, m.omega, 1e-5);
        assertEquals(0, m.x, 0.1);

        leftMmS = 100; // turning clockwise in place: left forward, right back
        rightMmS = -100;
        backMmS = 0;
        odo.updateAll();
        assertEquals(0.2 / OctoConfig.TRACK_WIDTH_MM, SharedData.getShotMotion().omega, 5e-5);
    }

    /** Aim pose = pose + velocity * PREDICTION_MS, in the field frame, with the heading. The real pose stays what it was. */
    @Test
    public void aimPoseIsAheadOfTheRobot_onlyWhileSwitchedOn() throws Exception {
        OdometryConfig.USE_PREDICTED_POSE = true;
        double ms = OdometryConfig.PREDICTION_MS;
        OctoQuadOdo odo = start(new Position(1000, 500, Math.toRadians(90))); // facing +y, so right is -x
        rightMmS = leftMmS = 800;
        backMmS = 300;
        odo.updateAll();
        assertShared(1000, 500, 90);
        Position aim = SharedData.getAimPosition();
        assertEquals(1000 - 0.3 * ms, aim.getX(), 0.5);
        assertEquals(500 + 0.8 * ms, aim.getY(), 0.5);
        assertEquals(90, Math.toDegrees(aim.getTheta()), 0.1);

        SharedData.setOdometryWheelIMUPosition(new Position(0, 0, 0)); // rezero: not the old prediction, right away
        assertNull(SharedData.getPredictedPosition());
        assertEquals(0, SharedData.getAimPosition().getX(), 0);

        leftMmS = 200; // clockwise in place
        rightMmS = -200;
        backMmS = WheelAndHeadingVote.PERP_FWD * 400 / OctoConfig.TRACK_WIDTH_MM; // that pod is off centre
        odo.updateAll();
        aim = SharedData.getAimPosition();
        assertEquals(Math.toDegrees(0.4 / OctoConfig.TRACK_WIDTH_MM * ms), Math.toDegrees(aim.getTheta()), 0.1);
        assertEquals(0, aim.getX(), 0.5);
        assertEquals(0, aim.getY(), 0.5);

        OdometryConfig.USE_PREDICTED_POSE = false; // live: no need to wait for the next tick
        assertEquals(0, SharedData.getAimPosition().getTheta(), 1e-9);
        OdometryConfig.USE_PREDICTED_POSE = true;
        assertNotNull(SharedData.getPredictedPosition());
        SharedData.resetRawSensors(); // next OpMode
        assertNull(SharedData.getPredictedPosition());
    }

    @Test
    public void predictionWrapsTheHeading_andRefusesABadVelocity() {
        Position p = PosePredictor.predict(new Position(0, 0, Math.toRadians(179)), 0, 0, Math.toRadians(2) / OdometryConfig.PREDICTION_MS);
        assertEquals(-179, Math.toDegrees(p.getTheta()), 1e-6);
        assertNull(PosePredictor.predict(new Position(0, 0, 0), Double.NaN, 0, 0));
        assertNull(PosePredictor.predict(new Position(0, 0, 0), 0, Double.NEGATIVE_INFINITY, 0));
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
