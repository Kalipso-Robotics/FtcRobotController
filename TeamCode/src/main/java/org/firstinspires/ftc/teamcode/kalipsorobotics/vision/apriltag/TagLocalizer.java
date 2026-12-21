package org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;

/**
 * One tag in one frame -> which spot it is in (Cell UP or DOWN) and the robot pose it says.
 *
 * UP/DOWN comes from the tag's HEIGHT (levelled t + camera height) and nothing else, so a wrong AXES_TARGET_TO_TAG, or
 * no field map at all, cannot break the Hive vote. The pose then walks back through the DECODE chain, one link per line:
 *   camera in field -> turret in field -> robot in field.
 * No Limelight orientation (Euler) is used anywhere: positions only.
 */
public final class TagLocalizer {
    private TagLocalizer() {}

    /** The camera-frame tag position (mm; x right, y down, z out of the lens) levelled by the camera pitch: {forward, right, up}. */
    static double[] level(double[] tMm) {
        double pitch = Math.toRadians(AprilTagConfig.CAM_PITCH_DEG);
        double up = tMm[2] * Math.sin(pitch) - tMm[1] * Math.cos(pitch);       // above the lens
        double forward = tMm[2] * Math.cos(pitch) + tMm[1] * Math.sin(pitch);  // flat, along the camera's aim
        return new double[]{forward, tMm[0], up};
    }

    public static TagFix solve(FieldMap map, TagObservation obs, double turretRad, AllianceColor alliance) {
        return solve(map, obs, turretRad, alliance, AprilTagConfig.AXES_TARGET_TO_TAG);
    }

    public static TagFix solve(FieldMap map, TagObservation obs, double turretRad, AllianceColor alliance, double[][] axes) {
        int id = obs.getTagId();
        TagFix fix = new TagFix(id, turretRad);
        if (id < 30 || id > 45) return fix; // UNKNOWN_ID
        fix.ours = AprilTagConfig.ownCellOf(id, alliance) != 0;

        double[] t = {obs.getTagRelCamXMM(), obs.getTagRelCamYMM(), obs.getTagRelCamZMM()};
        double[] level = level(t);
        fix.distM = Math.sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]) / 1000;
        fix.tagHeightMm = AprilTagConfig.CAM_HEIGHT_MM + level[2];

        // 1. UP or DOWN by height: within the tolerance of a spot's height (the nearer one if both), else BETWEEN.
        FieldMap.TagPose[] spots = map == null ? null : map.candidates(id);
        double upZ = spots != null ? spots[0].pos[2] * 1000 : AprilTagConfig.cellTagHeightMm(true);
        double downZ = spots != null ? spots[1].pos[2] * 1000 : AprilTagConfig.cellTagHeightMm(false);
        double offUp = Math.abs(fix.tagHeightMm - upZ);
        double offDown = Math.abs(fix.tagHeightMm - downZ);
        boolean nearUp = offUp <= AprilTagConfig.TAG_HEIGHT_TOLERANCE_MM;
        boolean nearDown = offDown <= AprilTagConfig.TAG_HEIGHT_TOLERANCE_MM;
        if (!nearUp && !nearDown) {
            fix.status = TagFix.Status.BETWEEN;
            return fix;
        }
        boolean up = nearUp && (!nearDown || offUp <= offDown);
        fix.status = up ? TagFix.Status.UP : TagFix.Status.DOWN;
        if (spots == null) return fix; // no field map: the vote still works, there is just no pose

        // 2. Where that tag is, and where it is in the robot frame (for the x/y pass in VisionWindow).
        FieldMap.TagPose spot = spots[up ? 0 : 1];
        fix.tagFieldXY = FieldMap.toAllianceXY(spot, alliance);
        Position turretInRobot = new Position(TurretConfig.ROBOT_REL_TURRET_POINT.getX(), TurretConfig.ROBOT_REL_TURRET_POINT.getY(), turretRad);
        Position camInRobot = AprilTagConfig.TURRET_REL_CAM_POS.toNewFrame(turretInRobot);
        Position tagInRobot = new Position(level[0], level[1], 0).toNewFrame(camInRobot);
        fix.tagInRobotXY = new double[]{tagInRobot.getX(), tagInRobot.getY()};

        // 3. The pose from p and the chain. No p (e.g. a non-Limelight camera) = no pose.
        double[] p = obs.getCamInTagM();
        if (p == null) return fix;
        FieldMap.CameraFix cam = FieldMap.solveCamera(spot, p, t, alliance, axes);
        fix.camZMm = cam.camZMm;
        fix.camPitchDeg = cam.camPitchDeg;
        fix.camInField = cam.camInField;
        Position turretInField = AprilTagConfig.TURRET_REL_CAM_POS.inverse().toNewFrame(fix.camInField);
        fix.robotInField = turretInRobot.inverse().toNewFrame(turretInField);
        return fix;
    }
}
