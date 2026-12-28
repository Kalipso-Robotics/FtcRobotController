package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.FieldMap;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagFix;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagLocalizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagObservation;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.VisionWindow;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * WHICH CELL IS UP (the Action, every frame): checked on the Cell we are looking at (the auto's look Cell on
 * SharedData, else the Cell on the robot's half, by odometry) with ONE tag: red A 34, red B 33, blue A 42, blue B 41.
 * That tag seen and more than UP_MIN_DISTANCE_MM (1150 mm, straight line from the camera) away = that Cell is up;
 * otherwise that Cell is down (the other one is up). Several frames must agree (the window below) before SharedData
 * changes, so one frame that misses the tag does not flip it.
 * The tag-height math below (solve) is still used for "tipping" and for the robot position; its own up-Cell answer
 * (Fix.upCell) is no longer what goes on SharedData.
 *
 * solve() turns ONE camera frame of HIVE tags into two answers:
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
 * The per-frame math (solve) is pure Java, no hardware, so HiveStateDetectionActionTest checks it on the laptop.
 *
 * As an Action (run next to AprilTagDetectionAction on the vision thread, OpModeUtilities.runAprilTagExecutorService)
 * it reads the tags AprilTagDetectionAction detects and turns them into (1) a robot field position for re-zeroing
 * odometry and (2) the goal state, both on SharedData. The goal state (SharedData.getHiveUpCell etc.) is worked out
 * ONLY here (updateHiveState): movement code reads it and never reasons about tags, tipping or camera health itself.
 *
 * One frame can be wrong (motion blur, a HIVE mid-swing), so both answers come from a sliding window of the last
 * AprilTagConfig.HIVE_WINDOW_FRAMES frames (none older than HIVE_WINDOW_MAX_AGE_MS): a CELL must win several frames,
 * the position is their average (kept as an offset from odometry, so it does not lag while driving).
 * Heading comes from odometry (IMU) unless 2+ tags give one.
 * ponytail: uses the pose at processing time, not at frame capture; error ~ speed * Limelight latency (~40 ms).
 * Re-zero while slow, or look the pose up with SharedData.getOdometryWheelIMUPositionAt if that is ever not enough.
 */
public class HiveStateDetectionAction extends Action {
    public static final String TAG = "Vision_Hive";
    public static int MIN_UP_TAGS = 3; // (old rule, no longer used for the up Cell)
    public static double UP_MIN_DISTANCE_MM = 1150; // the Cell's up-check tag further than this from the camera = that Cell up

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
     * The Hive vote of ONE frame, from the per-tag fixes (TagLocalizer): our tags' UP/DOWN status votes, BETWEEN = the
     * Hive is moving. Same rule as solve() (at least 2 votes on one side and none on the other; one stray BETWEEN tag
     * does not call a tip when the others agree), but it needs neither the field map nor the axes. Opponent tags are
     * ignored here. robot is always null: the pose comes from the VisionWindow.
     */
    public static Fix vote(List<TagFix> fixes) {
        int votesAUp = 0, votesBUp = 0, used = 0;
        boolean someTagBetweenBands = false;
        for (TagFix f : fixes) {
            if (!f.ours) continue;
            if (f.status == TagFix.Status.BETWEEN) {
                someTagBetweenBands = true;
                continue;
            }
            if (f.status != TagFix.Status.UP && f.status != TagFix.Status.DOWN) continue;
            // "My A tag is up" and "my B tag is down" both mean A is up. Cell A tags are the first of ownCellOf's two ranges.
            boolean tagIsCellA = isCellA(f.id);
            boolean saysAUp = tagIsCellA == (f.status == TagFix.Status.UP);
            if (saysAUp) votesAUp++;
            else votesBUp++;
            used++;
        }
        Cell upCell = null;
        if (votesAUp >= MIN_VOTES_FOR_STATE && votesBUp == 0) upCell = Cell.A;
        if (votesBUp >= MIN_VOTES_FOR_STATE && votesAUp == 0) upCell = Cell.B;
        boolean votesSplit = votesAUp > 0 && votesBUp > 0;
        boolean tipping = votesSplit || (someTagBetweenBands && upCell == null);
        return new Fix(null, upCell, tipping, used);
    }

    /** Tags 34-37 (red) and 42-45 (blue) are Cell A, 30-33 and 38-41 are Cell B. */
    private static boolean isCellA(int id) {
        return (id >= 34 && id <= 37) || (id >= 42 && id <= 45);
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

    // =================== The Action: window + goal state + position fix (moved from AprilTagDetectionAction) ===================

    private final AprilTagDetectionAction detection;
    private final Turret turret;
    private final AllianceColor allianceColor;
    private final FieldMap fieldMap = FieldMap.tryLoad(); // null = maps missing: the Hive vote still works, there is no vision pose
    private final VisionWindow visionWindow = new VisionWindow();

    /** What the last handled frame looked like, for the test OpMode screen and logs. Immutable once published. */
    public static final class FrameSnapshot {
        public final long frame;            // the detection frame count
        public final List<TagFix> fixes;    // one per tag in the frame
        public final long solveUs;          // microseconds spent solving every tag of this frame
        public final boolean robotStill, turretStill;
        public final Position odometry;     // odometry when the frame was handled

        FrameSnapshot(long frame, List<TagFix> fixes, long solveUs, boolean robotStill, boolean turretStill, Position odometry) {
            this.frame = frame;
            this.fixes = fixes;
            this.solveUs = solveUs;
            this.robotStill = robotStill;
            this.turretStill = turretStill;
            this.odometry = odometry;
        }
    }

    private volatile FrameSnapshot lastFrame = null;

    /** The newest handled frame, or null before the first one. */
    public FrameSnapshot getLastFrame() {
        return lastFrame;
    }

    private long lastFrameCount = -1;
    private long seenCameraOnCount;
    private boolean wasEnabled = true;
    private volatile Cell lookCell = null;          // the Cell the last frame was checked on
    private volatile boolean lookCellFromAuto = false;

    // Sliding window (ring buffer): slot nextSlot is overwritten next. Each slot is one camera frame.
    private final Cell[] windowUpCell = new Cell[AprilTagConfig.HIVE_WINDOW_FRAMES];
    private final boolean[] windowTipping = new boolean[AprilTagConfig.HIVE_WINDOW_FRAMES];
    private final boolean[] windowHasPosition = new boolean[AprilTagConfig.HIVE_WINDOW_FRAMES];
    // Position is kept as "how far odometry was off" (camera fix minus odometry at that frame), so it does not lag
    // behind while the robot drives: publishing adds the offset to where odometry is NOW.
    private final double[] windowOffsetX = new double[AprilTagConfig.HIVE_WINDOW_FRAMES];
    private final double[] windowOffsetY = new double[AprilTagConfig.HIVE_WINDOW_FRAMES];
    // Heading the same way: tag heading minus odometry heading at that frame (only frames with 2+ tags have one).
    private final boolean[] windowHasHeading = new boolean[AprilTagConfig.HIVE_WINDOW_FRAMES];
    private final double[] windowOffsetTheta = new double[AprilTagConfig.HIVE_WINDOW_FRAMES];
    private final long[] windowNanos = new long[AprilTagConfig.HIVE_WINDOW_FRAMES]; // when the frame was handled
    private int nextSlot = 0;
    private int framesInWindow = 0;
    private int seenOdometryJumpCount = SharedData.getOdometryJumpCount();

    // For the "no tags during a look = that Cell is down" rule: the quiet time starts at the latest of these.
    private long cameraOnNanos = System.nanoTime(); // camera (re)started: no frames yet does not mean no tags
    private long lastTagFrameNanos = 0;             // a frame had one of our tags (or said tipping)
    private long lastTurretMovingNanos = 0;         // the turret moved: the camera was pointing somewhere else
    private long lastTippingNanos = 0;              // the Hive was swinging

    /** Reads the tags detection finds (run both on the vision thread: OpModeUtilities.runAprilTagExecutorService). */
    public HiveStateDetectionAction(AprilTagDetectionAction detection, Turret turret, AllianceColor allianceColor) {
        this.detection = detection;
        this.turret = turret;
        this.allianceColor = allianceColor;
        this.seenCameraOnCount = detection.getCameraOnCount();
    }

    @Override
    protected synchronized void update() {
        // Action only logs "STARTED" until a subclass sets this; this runs every 10 ms, so without it the
        // STARTED spam evicts every other log from logcat.
        hasStarted = true;

        // Camera turned off: nobody is watching any more, so don't leave the HIVE blocked forever.
        // The up Cell is already where a swing ends.
        boolean enabled = detection.isEnabled();
        if (!enabled) {
            if (wasEnabled) SharedData.setHiveTipping(false);
            wasEnabled = false;
            return;
        }
        wasEnabled = true;
        // Camera turned back on: old frames are from another viewpoint.
        long cameraOnCount = detection.getCameraOnCount();
        if (cameraOnCount != seenCameraOnCount) {
            seenCameraOnCount = cameraOnCount;
            clearWindow();
            cameraOnNanos = System.nanoTime();
        }

        // Odometry was reset: offsets measured before the jump would count the correction twice.
        int jumpCount = SharedData.getOdometryJumpCount();
        if (jumpCount != seenOdometryJumpCount) {
            seenOdometryJumpCount = jumpCount;
            clearWindow();
            SharedData.clearLimelightFix();
            KLog.d(TAG, "event=windowCleared reason=odometryJump");
        }

        // Only a frame we have not handled yet.
        long frameCount = detection.getFrameCount();
        if (frameCount == lastFrameCount) return;
        lastFrameCount = frameCount;
        boolean cameraKnowsFrames = detection.cameraNumbersFrames();

        long now = System.nanoTime();
        boolean turretMoving = turret != null && turret.isMoving();
        List<TagObservation> observations = detection.getLatestTags();

        Position odometry = SharedData.getOdometryWheelIMUPosition();

        // Which Cell we are looking at: the one the auto asked for (SharedData look Cell, set by WaitForHiveAction),
        // else the Cell on the robot's half of the field (odometry).
        Cell askedLook = SharedData.getHiveLookCell();
        Cell lookingAt = askedLook != null ? askedLook : cellOnRobotsHalf(odometry);
        lookCell = lookingAt;
        lookCellFromAuto = askedLook != null;

        // Which Cell is up, by the team's rule, checked on the Cell we are looking at with ONE tag (upCheckTagId):
        //   red A: tag 34, red B: tag 33, blue A: tag 42, blue B: tag 41.
        //   That tag seen AND further than UP_MIN_DISTANCE_MM (1150 mm) from the camera = that Cell is up.
        //   Otherwise (not seen, or closer) = that Cell is down, so the other Cell is up.
        int checkTagId = upCheckTagId(lookingAt, allianceColor);
        double checkTagDistMm = rawCameraDistanceMm(observations, checkTagId); // NaN = tag not in this frame
        boolean lookCellUp = !Double.isNaN(checkTagDistMm) && checkTagDistMm > UP_MIN_DISTANCE_MM;
        Cell upVote = lookCellUp ? lookingAt : lookingAt.other();
        KLog.d(TAG, () -> String.format(Locale.US, "event=upCheck look=%s tag=%d distMm=%.0f minMm=%.0f -> %s up",
                lookingAt, checkTagId, checkTagDistMm, UP_MIN_DISTANCE_MM, upVote));

        // Every tag of this frame -> which spot it is in and the robot pose it says (TagLocalizer).
        double turretRad = turret.getAngleRad();
        List<TagFix> tagFixes = new ArrayList<>(observations.size());
        long solveStartNanos = System.nanoTime();
        for (TagObservation tag : observations) tagFixes.add(TagLocalizer.solve(fieldMap, tag, turretRad, allianceColor));
        long solveUs = (System.nanoTime() - solveStartNanos) / 1000;

        // Vision pose: samples only while the robot AND the turret are parked; any robot motion drops them.
        if (SharedData.consumeClearVisionWindow()) visionWindow.clear();
        boolean robotStill = isRobotStill();
        if (!robotStill) visionWindow.clear();
        for (TagFix tagFix : TagLocalizer.closest(tagFixes, AprilTagConfig.REZERO_CLOSEST_TAGS, odometry.getX(), odometry.getY())) visionWindow.offer(tagFix, now, robotStill, !turretMoving);
        SharedData.setVisionPose(fieldMap == null ? null : visionWindow.median(now, odometry.getTheta()), now);
        lastFrame = new FrameSnapshot(frameCount, tagFixes, solveUs, robotStill, !turretMoving, odometry);

        // Tipping comes from the tags' UP/DOWN/BETWEEN (the vote), the old robot position from the old solve (until T017).
        Fix voteFix = observations.isEmpty() ? null : vote(tagFixes);
        boolean tipping = voteFix != null && voteFix.tipping;
        boolean frameSaysSomething = (voteFix != null && voteFix.tagsUsed > 0) || tipping;
        Fix fix = null; // old path: offset window + SharedData.setLimelightFix, removed in T027
        if (!observations.isEmpty()) fix = solve(observations, odometry.getTheta(), turretRad, allianceColor);

        // A frame only votes while the camera is really looking at the Hive:
        //  - the turret is still (no turret encoder: mid-swing the camera points somewhere else), and
        //  - an empty frame only counts if the camera numbers its frames (else a dead camera looks like "no tags").
        boolean frameCanVote = !turretMoving && (cameraKnowsFrames || !observations.isEmpty());
        if (frameCanVote) {
            boolean positionUsable = fix != null && fix.robot != null;
            addToWindow(upVote, tipping, fix, positionUsable, now, odometry);
            if (positionUsable) publishPosition(now, fix, odometry);
        }
        // Every new frame, even one without our tags, so old frames (and an old "tipping") age out.
        // A camera that cannot number its frames gets no "no tags" reading: a dead one would look the same.
        updateHiveState(now, cameraKnowsFrames, frameSaysSomething, turretMoving);
    }

    /** True when odometry says the robot is slower than REZERO_MAX_SPEED_MM_S and turns slower than REZERO_MAX_TURN_DEG_S. */
    private static boolean isRobotStill() {
        Velocity v = SharedData.peekOdometryWheelIMUVelocity();
        // SharedData velocities are mm/ms and rad/ms.
        double speedMmPerS = Math.hypot(v.getX(), v.getY()) * 1000;
        double turnDegPerS = Math.abs(Math.toDegrees(v.getTheta())) * 1000;
        return speedMmPerS <= AprilTagConfig.REZERO_MAX_SPEED_MM_S && turnDegPerS <= AprilTagConfig.REZERO_MAX_TURN_DEG_S;
    }

    // ---- Sliding window: the last HIVE_WINDOW_FRAMES frames, at most HIVE_WINDOW_MAX_AGE_MS old ----

    /**
     * The Cell on the robot's half of the field, from odometry in OUR alliance's own frame: the high-y half (y at or
     * past the field middle, where the Hive is) is Cell A's end, the low-y half is Cell B's end.
     * Game manual 9.6: the Hive is in the center of the field with one Cell on each end (red: A 34-37 audience end,
     * B 30-33 far end; blue: A 42-45 far end, B 38-41 audience end).
     */
    private static Cell cellOnRobotsHalf(Position robot) {
        boolean onCellAHalf = robot.getY() >= FieldConfig.FIELD_MM / 2;
        return onCellAHalf ? Cell.A : Cell.B;
    }

    /** The Cell the last frame was checked on. */
    public Cell getLookCell() {
        return lookCell;
    }

    /** True if that Cell came from the auto's look (SharedData), false if it came from the robot's half. */
    public boolean isLookCellFromAuto() {
        return lookCellFromAuto;
    }

    /** The one tag that decides if a Cell is up: red A 34, red B 33, blue A 42, blue B 41. */
    public static int upCheckTagId(Cell cell, AllianceColor allianceColor) {
        boolean red = allianceColor == AllianceColor.RED;
        if (cell == Cell.A) return red ? 34 : 42;
        return red ? 33 : 41;
    }

    /**
     * Straight-line distance (mm) from the camera to this tag, from the raw camera-frame position (x, y, z),
     * NaN if the tag is not in this frame.
     */
    static double rawCameraDistanceMm(List<TagObservation> observations, int tagId) {
        for (TagObservation tag : observations) {
            if (tag.getTagId() != tagId) continue;
            double x = tag.getTagRelCamXMM(), y = tag.getTagRelCamYMM(), z = tag.getTagRelCamZMM();
            return Math.sqrt(x * x + y * y + z * z);
        }
        return Double.NaN;
    }

    /** How many of these tag ids are in this frame (each id counted once). */
    private static int countTags(List<TagObservation> observations, int[] ids) {
        int count = 0;
        for (int id : ids) {
            for (TagObservation tag : observations) {
                if (tag.getTagId() == id) {
                    count++;
                    break;
                }
            }
        }
        return count;
    }

    /** Put one frame into the window: its up-Cell vote, whether it says tipping, and (if usable) its position. */
    void addToWindow(Cell upVote, boolean tipping, Fix fix, boolean positionUsable, long nowNanos, Position odometryAtFrame) {
        windowUpCell[nextSlot] = upVote;
        windowTipping[nextSlot] = tipping;
        windowHasPosition[nextSlot] = positionUsable;
        if (positionUsable) {
            windowOffsetX[nextSlot] = fix.robot.getX() - odometryAtFrame.getX();
            windowOffsetY[nextSlot] = fix.robot.getY() - odometryAtFrame.getY();
        }
        windowHasHeading[nextSlot] = positionUsable && fix.hasHeading();
        if (windowHasHeading[nextSlot]) {
            windowOffsetTheta[nextSlot] = MathFunctions.angleWrapRad(fix.headingRad - odometryAtFrame.getTheta());
        }
        windowNanos[nextSlot] = nowNanos;
        nextSlot = (nextSlot + 1) % AprilTagConfig.HIVE_WINDOW_FRAMES;
        framesInWindow = Math.min(framesInWindow + 1, AprilTagConfig.HIVE_WINDOW_FRAMES);
    }

    private void clearWindow() {
        visionWindow.clear();
        framesInWindow = 0;
        nextSlot = 0;
        lastFrameCount = -1;
    }

    /** True if slot i is recent enough to count (a frame from before the robot looked away does not). */
    private boolean isFresh(int i, long nowNanos) {
        return (nowNanos - windowNanos[i]) / 1e6 <= AprilTagConfig.HIVE_WINDOW_MAX_AGE_MS;
    }

    /** The CELL that wins the window, or null if none wins. */
    Cell windowUpCell(long nowNanos) {
        int framesSayA = 0;
        int framesSayB = 0;
        for (int i = 0; i < framesInWindow; i++) {
            if (!isFresh(i, nowNanos)) continue;
            if (windowUpCell[i] == Cell.A) framesSayA++;
            if (windowUpCell[i] == Cell.B) framesSayB++;
        }
        if (framesSayA >= AprilTagConfig.HIVE_WINDOW_MIN_AGREE && framesSayB == 0) return Cell.A;
        if (framesSayB >= AprilTagConfig.HIVE_WINDOW_MIN_AGREE && framesSayA == 0) return Cell.B;
        return null;
    }

    /** True if enough recent frames say the HIVE is tipping. */
    boolean windowTipping(long nowNanos) {
        int framesSayTipping = 0;
        for (int i = 0; i < framesInWindow; i++) {
            if (isFresh(i, nowNanos) && windowTipping[i]) framesSayTipping++;
        }
        return framesSayTipping >= AprilTagConfig.HIVE_WINDOW_MIN_TIPPING;
    }

    /** Average recent heading offset (rad), NaN with fewer than HIVE_WINDOW_MIN_FIXES recent frames that had one. */
    double windowHeadingOffset(long nowNanos) {
        int count = 0;
        double sumSin = 0, sumCos = 0; // angles: average on the circle
        for (int i = 0; i < framesInWindow; i++) {
            if (!isFresh(i, nowNanos) || !windowHasHeading[i]) continue;
            sumSin += Math.sin(windowOffsetTheta[i]);
            sumCos += Math.cos(windowOffsetTheta[i]);
            count++;
        }
        return count < AprilTagConfig.HIVE_WINDOW_MIN_FIXES ? Double.NaN : Math.atan2(sumSin, sumCos);
    }

    /** Odometry now plus the average recent offset, or null with fewer than HIVE_WINDOW_MIN_FIXES recent fixes. */
    Position windowPosition(long nowNanos, Position odometryNow) {
        int count = 0;
        double sumX = 0;
        double sumY = 0;
        for (int i = 0; i < framesInWindow; i++) {
            if (!isFresh(i, nowNanos) || !windowHasPosition[i]) continue;
            sumX += windowOffsetX[i];
            sumY += windowOffsetY[i];
            count++;
        }
        if (count < AprilTagConfig.HIVE_WINDOW_MIN_FIXES) return null;
        return new Position(odometryNow.getX() + sumX / count, odometryNow.getY() + sumY / count, odometryNow.getTheta());
    }

    // ---- Goal state: the one place that works out which Cell is up ----

    /**
     * Turn the window (plus the look the auto asked for) into the goal state and set it on SharedData. Rules, first
     * match wins:
     *   1. tipping: upCell becomes the OTHER Cell the moment the swing is first seen (a tip only goes one way), so a
     *      reader that times out mid-swing already has the right answer;
     *   2. the window agrees on a Cell: that Cell (a wrong "tip" blip is corrected here);
     *   3. a look is on, the camera numbers its frames, the turret is still, and no frame had our tags for
     *      HIVE_NO_TAGS_MS: the looked-at Cell is down, so the other one is up;
     *   4. otherwise nothing changes (the Hive only moves on a tip).
     */
    void updateHiveState(long nowNanos, boolean realFrame, boolean frameHadTags, boolean turretMoving) {
        Cell winner = windowUpCell(nowNanos);
        boolean tipping = windowTipping(nowNanos);
        if (frameHadTags) lastTagFrameNanos = nowNanos;
        if (turretMoving) lastTurretMovingNanos = nowNanos;
        if (tipping) lastTippingNanos = nowNanos;
        if (realFrame) SharedData.setHiveFrameNanos(nowNanos); // the camera is alive

        // What is on SharedData now: our own last answer, or the OpMode's start assumption.
        Cell was = SharedData.getHiveUpCell();
        SharedData.HiveUpCellSource wasSource = SharedData.getHiveUpCellSource();
        boolean wasTipping = SharedData.isHiveTipping();
        Cell lookCell = SharedData.getHiveLookCell(); // Cell first, then its start (see SharedData)
        long lookStartNanos = SharedData.getHiveLookStartNanos();

        Cell up = was;
        SharedData.HiveUpCellSource source = wasSource;

        if (tipping) {
            if (!wasTipping && was != null) {
                up = was.other();
                source = SharedData.HiveUpCellSource.TIP;
            }
        } else if (winner != null) {
            up = winner;
            source = SharedData.HiveUpCellSource.SEEN;
            SharedData.setHiveReadingNanos(nowNanos);
        } else if (lookCell != null && realFrame && !turretMoving && lookCellInRange(lookCell)) {
            long quietSince = Math.max(Math.max(lookStartNanos, cameraOnNanos),
                    Math.max(lastTagFrameNanos, Math.max(lastTurretMovingNanos, lastTippingNanos)));
            double quietMs = (nowNanos - quietSince) / 1e6;
            if (quietMs >= AprilTagConfig.HIVE_NO_TAGS_MS) {
                up = lookCell.other();
                source = SharedData.HiveUpCellSource.NO_TAGS;
                SharedData.setHiveReadingNanos(nowNanos);
            }
        }

        SharedData.setHiveUpCell(up, source);
        SharedData.setHiveTipping(tipping);

        if (up != was || source != wasSource || tipping != wasTipping) {
            Cell nowUp = up;
            SharedData.HiveUpCellSource why = source;
            String counts = windowCounts(nowNanos);
            KLog.d(TAG, () -> "event=goalState upCell=" + nowUp + " was=" + was + " tipping=" + tipping
                    + " source=" + why + " look=" + lookCell + " winner=" + winner + " " + counts
                    + " frameHadTags=" + frameHadTags + " turretMoving=" + turretMoving);
        }
    }

    private boolean loggedOutOfRange = false;

    /**
     * True if the robot is close enough to the looked-at Cell for "no tags" to mean "down". Further out the camera
     * misses tags on an up Cell too (AprilTagConfig.HIVE_NO_TAGS_MAX_DIST_MM).
     */
    private boolean lookCellInRange(Cell lookCell) {
        Point target = lookCell == Cell.A ? ShooterConfig.TARGET_POINT_1 : ShooterConfig.TARGET_POINT_2;
        Position robot = SharedData.getOdometryWheelIMUPosition();
        double dist = Math.hypot(robot.getX() - target.getX(), robot.getY() - target.getY());
        boolean inRange = dist <= AprilTagConfig.HIVE_NO_TAGS_MAX_DIST_MM;
        if (!inRange && !loggedOutOfRange) {
            loggedOutOfRange = true; // once per OpMode: this runs every frame
            KLog.d(TAG, () -> String.format(Locale.US, "event=noTagsIgnored reason=tooFar look=%s distMm=%.0f maxMm=%.0f",
                    lookCell, dist, AprilTagConfig.HIVE_NO_TAGS_MAX_DIST_MM));
        }
        return inRange;
    }

    /** Fresh frames in the window that say A up / B up / tipping, for the goalState log. */
    private String windowCounts(long nowNanos) {
        int a = 0, b = 0, t = 0, fresh = 0;
        for (int i = 0; i < framesInWindow; i++) {
            if (!isFresh(i, nowNanos)) continue;
            fresh++;
            if (windowUpCell[i] == Cell.A) a++;
            if (windowUpCell[i] == Cell.B) b++;
            if (windowTipping[i]) t++;
        }
        return "window(fresh=" + fresh + " A=" + a + " B=" + b + " tip=" + t + ")";
    }

    private void publishPosition(long nowNanos, Fix frameFix, Position odometryAtFrame) {
        Position odometryNow = SharedData.getOdometryWheelIMUPosition();
        Position fix = windowPosition(nowNanos, odometryNow);
        if (fix == null) return;
        double offX = fix.getX() - odometryNow.getX();
        double offY = fix.getY() - odometryNow.getY();
        double offTheta = windowHeadingOffset(nowNanos);
        if (!Double.isNaN(offTheta)) fix = new Position(fix.getX(), fix.getY(), MathFunctions.angleWrapRad(odometryNow.getTheta() + offTheta));
        SharedData.setLimelightFix(fix, offX, offY, offTheta);
        Position published = fix;
        if (KLog.isDebug()) {
            // Frame vs odometry side by side, to find why the fix error changes with heading / turret angle.
            KLog.d(TAG, () -> String.format(Locale.US,
                    "event=fix x=%.0f y=%.0f deg=%.1f offX=%.0f offY=%.0f offDeg=%.1f frameX=%.0f frameY=%.0f frameDeg=%.1f odoX=%.0f odoY=%.0f odoDeg=%.1f turretDeg=%.1f tags=%d",
                    published.getX(), published.getY(), Math.toDegrees(published.getTheta()), offX, offY, Math.toDegrees(offTheta),
                    frameFix.robot.getX(), frameFix.robot.getY(), Math.toDegrees(frameFix.headingRad),
                    odometryAtFrame.getX(), odometryAtFrame.getY(), Math.toDegrees(odometryAtFrame.getTheta()),
                    Math.toDegrees(turret.getAngleRad()), frameFix.tagsUsed));
        }
    }
}
