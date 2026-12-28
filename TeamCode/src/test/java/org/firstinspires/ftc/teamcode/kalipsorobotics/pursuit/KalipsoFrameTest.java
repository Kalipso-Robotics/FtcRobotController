package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.FieldMap;
import org.junit.Test;

public class KalipsoFrameTest {
    private static final double METERS_TO_INCHES = 1000 / 25.4;

    @Test
    public void posesAndVelocitiesRoundTrip() {
        Position start = new Position(787, 3417.5, Math.toRadians(180));
        Position back = KalipsoFrame.toKalipso(KalipsoFrame.toPedro(start));
        assertEquals(start.getX(), back.getX(), 1e-9);
        assertEquals(start.getY(), back.getY(), 1e-9);
        assertEquals(start.getTheta(), back.getTheta(), 1e-12);

        ChassisSpeeds v = KalipsoFrame.velocityToKalipso(KalipsoFrame.velocityToPedro(500, -300, 1.5));
        assertEquals(500, v.vx, 1e-9);
        assertEquals(-300, v.vy, 1e-9);
        assertEquals(1.5, v.omega, 1e-12);
    }

    /** Moving for a moment and then converting has to give the same pose as converting first. */
    @Test
    public void aVelocityMovesTheConvertedPoseTheSameWay() {
        double dt = 0.1;
        Position before = new Position(800, 1200, 0.4);
        Pose2d after = KalipsoFrame.toPedro(before.getX() + 500 * dt, before.getY() - 300 * dt, before.getTheta() + 1.5 * dt);
        ChassisSpeeds v = KalipsoFrame.velocityToPedro(500, -300, 1.5);
        Pose2d pose = KalipsoFrame.toPedro(before);
        assertEquals(after.x, pose.x + v.vx * dt, 1e-9);
        assertEquals(after.y, pose.y + v.vy * dt, 1e-9);
        assertEquals(after.heading, pose.heading + v.omega * dt, 1e-12);
    }

    /**
     * A camera facing every Hive tag, once in FTC field coordinates turned into Pedro's by Pedro's own
     * formula, and once through Kalipso's red frame.
     */
    @Test
    public void hiveTagsMatchPedrosFtcConversion() {
        FieldMap map = FieldMap.tryLoad();
        assertNotNull(FieldMap.loadError, map);
        double[] cameraFromTag = {0.3, 0.1, -1.2};
        double[] tagStraightAhead = {0, 0, 1000};
        for (int id = 30; id <= 45; id++) {
            for (FieldMap.TagPose tag : map.candidates(id)) {
                double[] xy = FieldMap.toAllianceXY(tag, AllianceColor.RED);
                assertPedro(tag.pos[0], tag.pos[1], 0, new Position(xy[0], xy[1], Math.PI / 2));

                double[] ftc = tag.pos.clone();
                for (int j = 0; j < 3; j++) {
                    for (int i = 0; i < 3; i++) {
                        for (int k = 0; k < 3; k++) {
                            ftc[j] += tag.rot[j][i] * AprilTagConfig.AXES_TARGET_TO_TAG[i][k] * cameraFromTag[k];
                        }
                    }
                }
                double ftcHeading = Math.atan2(tag.pos[1] - ftc[1], tag.pos[0] - ftc[0]);
                assertPedro(ftc[0], ftc[1], ftcHeading,
                        FieldMap.solveCamera(tag, cameraFromTag, tagStraightAhead, AllianceColor.RED).camInField);
            }
        }
    }

    private static void assertPedro(double ftcXm, double ftcYm, double ftcHeading, Position kalipso) {
        Pose2d actual = KalipsoFrame.toPedro(kalipso);
        assertEquals(ftcYm * METERS_TO_INCHES + 72, actual.x, 1e-6);
        assertEquals(72 - ftcXm * METERS_TO_INCHES, actual.y, 1e-6);
        assertEquals(0, Math.IEEEremainder(ftcHeading - Math.PI / 2 - actual.heading, 2 * Math.PI), 1e-9);
    }
}
