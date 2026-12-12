package org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import java.util.List;

/**
 * Turns ONE camera frame of HIVE tags into two answers:
 *   1. the goal state: which of our CELLs is up (A or B), or "tipping" when the HIVE is swinging or the tags disagree;
 *   2. the robot's field x/y (heading stays from the IMU).
 *
 * How (picture the camera looking up at the four tags under a CELL):
 *   - The camera says where each tag is in front of it. Tilting that by the camera pitch gives the tag's HEIGHT.
 *   - A tag sits ~360 mm higher when its CELL is up than when it is down, so the height says "up" or "down".
 *   - Each tag votes: an A tag that is up, or a B tag that is down, means "A is up". Majority (at least 2, none
 *     against) wins.
 *   - Knowing where that tag really is on the field, we walk back from the tag through camera -> turret -> robot to
 *     get one robot x/y per tag, then average them.
 *   - Heading: with 2+ of our tags in view, their spots in the robot frame (camera -> turret -> robot, so the turret
 *     angle is in it) are rotated onto their known field spots; that best-fit rotation is the robot heading. The x/y
 *     is then worked out with that heading. With 1 tag there is no heading and x/y uses the IMU heading.
 *     Uses tag POSITIONS only, not a tag's own rotation: the printed orientation of the underside tags is not known.
 *     No turret encoder: a turret that is not where it was commanded turns the vision heading by the same error.
 *
 * Pure Java math, no hardware, so HiveTagLocalizerTest checks it on the laptop.
 * The sliding window over several frames lives in AprilTagDetectionAction.
 */
public final class HiveTagLocalizer {

    private HiveTagLocalizer() {
    }

    /** Our two CELLs. A = the high-y CELL of our own frame, B = the low-y one (see FieldConfig). */
    public enum Cell {
        A, // high-y CELL
        B; // low-y CELL

        /** The other Cell of the same Hive (a tip always ends with the other one up). */
        public Cell other() {
            return this == A ? B : A;
        }
    }

    /** What one frame says. */
    public static final class Fix {
        public final Point robot;     // robot field x/y in mm, null = the tags gave no trustworthy position
        public final Cell upCell;     // which of our CELLs is up, null = not sure (too few tags, or tipping)
        public final boolean tipping; // true = a tag was between its up and down heights, or the tags disagreed
        public final int tagsUsed;    // tags that were ours and gave a clear up/down height
        public final double headingRad; // robot heading from the tags, NaN = not solved (fewer than 2 tags, too close together)

        public Fix(Point robot, Cell upCell, boolean tipping, int tagsUsed) {
            this(robot, upCell, tipping, tagsUsed, Double.NaN);
        }

        public Fix(Point robot, Cell upCell, boolean tipping, int tagsUsed, double headingRad) {
            this.robot = robot;
            this.upCell = upCell;
            this.tipping = tipping;
            this.tagsUsed = tagsUsed;
            this.headingRad = headingRad;
        }

        public boolean hasHeading() {
            return !Double.isNaN(headingRad);
        }
    }

    /**
     * What solve() did with ONE tag, for debugging the re-zero (LimelightTagPoseTest). Filled only when a list is
     * passed to solve(); the match code passes none.
     */
    public static final class TagDetail {
        public enum Status { NOT_OURS, BETWEEN_BANDS, USED }

        public final int id;
        public final Status status;
        public final char cell;            // 'A' / 'B', 0 = not one of our CELLs
        public final double camRightMM, camDownMM, camOutMM; // raw Limelight camera frame
        public final double heightMM;       // tag height above the floor from camera pitch + height
        public final double heightIfUpMM, heightIfDownMM;
        public final boolean looksUp;       // meaningful only when USED
        public final double tagForwardMM, tagRightMM;        // level camera frame
        public final double tagInRobotXMM, tagInRobotYMM;    // robot frame (x forward, y right)
        public final double tagFieldXMM, tagFieldYMM;        // where that tag is on the field (up or down spot)
        public double robotXMM, robotYMM;                    // robot x/y this tag says, NaN unless USED (set after the heading)

        TagDetail(int id, Status status, char cell, double camRightMM, double camDownMM, double camOutMM,
                  double heightMM, double heightIfUpMM, double heightIfDownMM, boolean looksUp,
                  double tagForwardMM, double tagRightMM, double tagInRobotXMM, double tagInRobotYMM,
                  double tagFieldXMM, double tagFieldYMM, double robotXMM, double robotYMM) {
            this.id = id;
            this.status = status;
            this.cell = cell;
            this.camRightMM = camRightMM;
            this.camDownMM = camDownMM;
            this.camOutMM = camOutMM;
            this.heightMM = heightMM;
            this.heightIfUpMM = heightIfUpMM;
            this.heightIfDownMM = heightIfDownMM;
            this.looksUp = looksUp;
            this.tagForwardMM = tagForwardMM;
            this.tagRightMM = tagRightMM;
            this.tagInRobotXMM = tagInRobotXMM;
            this.tagInRobotYMM = tagInRobotYMM;
            this.tagFieldXMM = tagFieldXMM;
            this.tagFieldYMM = tagFieldYMM;
            this.robotXMM = robotXMM;
            this.robotYMM = robotYMM;
        }
    }

    private static final double FIELD_MM = 144 * 25.4;
    private static final int MIN_VOTES_FOR_STATE = 2;

    /**
     * @param observations   every tag in this frame (camera frame, mm)
     * @param headingRad     robot heading from odometry (IMU)
     * @param turretAngleRad turret angle (commanded, there is no encoder)
     */
    public static Fix solve(List<TagObservation> observations, double headingRad, double turretAngleRad, AllianceColor allianceColor) {
        return solve(observations, headingRad, turretAngleRad, allianceColor, null);
    }

    /** Same as solve(), and when details is not null, adds one TagDetail per observation to it. */
    public static Fix solve(List<TagObservation> observations, double headingRad, double turretAngleRad, AllianceColor allianceColor,
                            List<TagDetail> details) {
        double pitch = Math.toRadians(AprilTagConfig.CAM_PITCH_DEG);

        // Where the camera is in the robot frame (x forward, y right). The turret angle turns the camera the same way it
        // aims (+ = clockwise, like heading). TODO-verify on the robot: turn the turret and check x/y holds still.
        Position camInRobot = AprilTagConfig.TURRET_REL_CAM_POS.toNewFrame(
                TurretConfig.ROBOT_REL_TURRET_POINT.getX(), TurretConfig.ROBOT_REL_TURRET_POINT.getY(), turretAngleRad);

        int votesAUp = 0;
        int votesBUp = 0;
        boolean someTagBetweenBands = false;

        // Each used tag: where it is in the robot frame and on the field. Robot x/y comes after the heading is known.
        int n = observations.size();
        double[] inRobotXs = new double[n], inRobotYs = new double[n];
        double[] fieldXs = new double[n], fieldYs = new double[n];
        TagDetail[] usedDetails = new TagDetail[n];
        int positions = 0;

        for (TagObservation tag : observations) {
            int id = tag.getTagId();

            // 1. Only our own CELLs' tags (backup for the Limelight's ID filter).
            char tagCell = AprilTagConfig.ownCellOf(id, allianceColor);
            if (tagCell == 0) {
                if (details != null) {
                    details.add(new TagDetail(id, TagDetail.Status.NOT_OURS, tagCell, tag.getTagRelCamXMM(), tag.getTagRelCamYMM(),
                            tag.getTagRelCamZMM(), Double.NaN, Double.NaN, Double.NaN, false, Double.NaN, Double.NaN,
                            Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN));
                }
                continue;
            }

            // 2. Camera frame (OpenCV: x right, y down, z out of the lens) -> level frame. The camera is pitched up.
            double camRight = tag.getTagRelCamXMM();
            double camDown = tag.getTagRelCamYMM();
            double camOut = tag.getTagRelCamZMM();
            double tagUp = camOut * Math.sin(pitch) - camDown * Math.cos(pitch);      // above the lens
            double tagForward = camOut * Math.cos(pitch) + camDown * Math.sin(pitch); // flat, along the camera's aim
            double tagRight = camRight;                                               // flat, to the camera's right
            double tagHeight = AprilTagConfig.CAM_HEIGHT_MM + tagUp;

            // 3. Up or down? Compare with where this tag would be in each case.
            double[] spotIfUp = AprilTagConfig.tagFieldXYZ(id, true, allianceColor);
            double[] spotIfDown = AprilTagConfig.tagFieldXYZ(id, false, allianceColor);
            boolean looksUp = Math.abs(tagHeight - spotIfUp[2]) <= AprilTagConfig.TAG_HEIGHT_TOLERANCE_MM;
            boolean looksDown = Math.abs(tagHeight - spotIfDown[2]) <= AprilTagConfig.TAG_HEIGHT_TOLERANCE_MM;
            if (looksUp == looksDown) { // in neither band (or, with a huge tolerance, both): HIVE is moving
                someTagBetweenBands = true;
                final double h = tagHeight, upZ = spotIfUp[2], downZ = spotIfDown[2], dist = camOut;
                KLog.d("Vision_TagBands", () -> String.format(java.util.Locale.US,
                        "event=betweenBands id=%d cell=%c heightMm=%.0f upZ=%.0f downZ=%.0f offUp=%.0f offDown=%.0f distMm=%.0f tol=%.0f tags=%d",
                        id, tagCell, h, upZ, downZ, h - upZ, h - downZ, dist, AprilTagConfig.TAG_HEIGHT_TOLERANCE_MM, observations.size()));
                if (details != null) {
                    details.add(new TagDetail(id, TagDetail.Status.BETWEEN_BANDS, tagCell, camRight, camDown, camOut, tagHeight,
                            spotIfUp[2], spotIfDown[2], false, tagForward, tagRight, Double.NaN, Double.NaN,
                            Double.NaN, Double.NaN, Double.NaN, Double.NaN));
                }
                continue;
            }

            // 4. Vote. "My A tag is up" and "my B tag is down" both mean A is up.
            boolean saysAUp = (tagCell == 'A') == looksUp;
            if (saysAUp) votesAUp++;
            else votesBUp++;

            // 5. Keep the tag's spot in the robot frame (camera -> turret -> robot) and on the field.
            double[] tagSpot = looksUp ? spotIfUp : spotIfDown;
            Position tagInRobot = new Position(tagForward, tagRight, 0).toNewFrame(camInRobot);
            inRobotXs[positions] = tagInRobot.getX();
            inRobotYs[positions] = tagInRobot.getY();
            fieldXs[positions] = tagSpot[0];
            fieldYs[positions] = tagSpot[1];
            if (details != null) {
                usedDetails[positions] = new TagDetail(id, TagDetail.Status.USED, tagCell, camRight, camDown, camOut, tagHeight,
                        spotIfUp[2], spotIfDown[2], looksUp, tagForward, tagRight, tagInRobot.getX(), tagInRobot.getY(),
                        tagSpot[0], tagSpot[1], Double.NaN, Double.NaN);
                details.add(usedDetails[positions]);
            }
            positions++;
        }

        // 6. Heading from the tags (2+), else the IMU's. Then robot x/y per tag: field spot minus (robot -> tag) turned
        //    by that heading.
        double visionHeading = fitHeading(inRobotXs, inRobotYs, fieldXs, fieldYs, positions);
        double useHeading = Double.isNaN(visionHeading) ? headingRad : visionHeading;
        double cos = Math.cos(useHeading);
        double sin = Math.sin(useHeading);
        double[] robotXs = new double[n];
        double[] robotYs = new double[n];
        for (int i = 0; i < positions; i++) {
            robotXs[i] = fieldXs[i] - (inRobotXs[i] * cos - inRobotYs[i] * sin);
            robotYs[i] = fieldYs[i] - (inRobotXs[i] * sin + inRobotYs[i] * cos);
            if (usedDetails[i] != null) {
                usedDetails[i].robotXMM = robotXs[i];
                usedDetails[i].robotYMM = robotYs[i];
            }
        }

        // Goal state: at least 2 votes on one side and none on the other.
        boolean votesSplit = votesAUp > 0 && votesBUp > 0;
        Cell upCell = null;
        if (votesAUp >= MIN_VOTES_FOR_STATE && votesBUp == 0) upCell = Cell.A;
        if (votesBUp >= MIN_VOTES_FOR_STATE && votesAUp == 0) upCell = Cell.B;
        // One stray tag between the bands (bad height at range or angle) must not call a tip when the other tags
        // agree on a Cell: that false "tipping" flipped the up Cell to the other one (TwoTipSoloAuto always "tipped").
        boolean tipping = votesSplit || (someTagBetweenBands && upCell == null);
        if (tipping) {
            final int a = votesAUp, b = votesBUp;
            final boolean between = someTagBetweenBands;
            KLog.d("Vision_TagBands", () -> "event=frameTipping votesAUp=" + a + " votesBUp=" + b + " betweenBands=" + between);
        }

        Point robot = averageIfTagsAgree(robotXs, robotYs, positions);
        // A heading from tags that disagree on the position is not trusted either.
        return new Fix(robot, upCell, tipping, positions, robot == null ? Double.NaN : visionHeading);
    }

    /**
     * Rotation that best turns the tags' robot-frame spots onto their field spots (2D least squares about the
     * centroids), i.e. the robot heading. NaN with fewer than 2 tags or tags closer than HEADING_MIN_BASELINE_MM.
     * Same rotation convention as the x/y step: field = R(heading) * robot.
     */
    static double fitHeading(double[] rx, double[] ry, double[] fx, double[] fy, int count) {
        if (count < 2) return Double.NaN;
        double rcx = 0, rcy = 0, fcx = 0, fcy = 0;
        for (int i = 0; i < count; i++) {
            rcx += rx[i]; rcy += ry[i]; fcx += fx[i]; fcy += fy[i];
        }
        rcx /= count; rcy /= count; fcx /= count; fcy /= count;
        double cross = 0, dot = 0, maxBaseline = 0;
        for (int i = 0; i < count; i++) {
            double ax = rx[i] - rcx, ay = ry[i] - rcy, bx = fx[i] - fcx, by = fy[i] - fcy;
            cross += ax * by - ay * bx;
            dot += ax * bx + ay * by;
            maxBaseline = Math.max(maxBaseline, Math.hypot(bx, by));
        }
        if (2 * maxBaseline < AprilTagConfig.HEADING_MIN_BASELINE_MM) return Double.NaN;
        return Math.atan2(cross, dot);
    }

    /** Average robot spot, or null if any tag is further than MAX_TAG_SPREAD_MM from it or it is off the field. */
    private static Point averageIfTagsAgree(double[] xs, double[] ys, int count) {
        if (count == 0) return null;
        double sumX = 0;
        double sumY = 0;
        for (int i = 0; i < count; i++) {
            sumX += xs[i];
            sumY += ys[i];
        }
        double averageX = sumX / count;
        double averageY = sumY / count;

        for (int i = 0; i < count; i++) {
            boolean tooFarFromAverage = Math.hypot(xs[i] - averageX, ys[i] - averageY) > AprilTagConfig.MAX_TAG_SPREAD_MM;
            if (tooFarFromAverage) return null;
        }
        boolean onField = averageX >= 0 && averageX <= FIELD_MM && averageY >= 0 && averageY <= FIELD_MM;
        return onField ? new Point(averageX, averageY) : null;
    }
}
