package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AprilTagCamera;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.HiveTagLocalizer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.LimelightAprilTagCamera;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.TagObservation;

import java.util.List;
import java.util.Locale;

/**
 * Turns HIVE tag sightings into (1) a robot field position for re-zeroing odometry and (2) the goal state, both on
 * SharedData. The per-frame math is HiveTagLocalizer. The goal state (SharedData.getHiveUpCell etc.) is worked out ONLY
 * here (updateHiveState): movement code reads it and never reasons about tags, tipping or camera health itself.
 * Runs on its own thread (OpModeUtilities.runAprilTagExecutorService).
 *
 * The camera sits behind AprilTagCamera, so the Arducam (KAprilTagProcessor) can replace the Limelight:
 *   new AprilTagDetectionAction(opModeUtilities, turret, alliance, kAprilTagProcessor);
 *
 * One frame can be wrong (motion blur, a HIVE mid-swing), so both answers come from a sliding window of the last
 * AprilTagConfig.HIVE_WINDOW_FRAMES frames (none older than HIVE_WINDOW_MAX_AGE_MS): a CELL must win several frames,
 * the position is their average (kept as an offset from odometry, so it does not lag while driving).
 * setEnabled(false) turns the camera off between viewpoints.
 *
 * Heading comes from odometry (IMU), so a fix only moves x and y.
 * ponytail: uses the pose at processing time, not at frame capture; error ~ speed * Limelight latency (~40 ms).
 * Re-zero while slow, or look the pose up with SharedData.getOdometryWheelIMUPositionAt if that is ever not enough.
 */
public class AprilTagDetectionAction extends Action {
    public static final String TAG = "Vision_Limelight";

    private final OpModeUtilities opModeUtilities;
    private final AprilTagCamera camera;
    private final Turret turret;
    private final AllianceColor allianceColor;

    private boolean enabled = true; // the constructor starts the camera
    private long lastFrameId = -1;

    // Sliding window (ring buffer): slot nextSlot is overwritten next. Each slot is one camera frame.
    private final HiveTagLocalizer.Cell[] windowUpCell = new HiveTagLocalizer.Cell[AprilTagConfig.HIVE_WINDOW_FRAMES];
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

    public AprilTagDetectionAction(OpModeUtilities opModeUtilities, Turret turret, AllianceColor allianceColor) {
        this(opModeUtilities, turret, allianceColor, new LimelightAprilTagCamera(opModeUtilities, allianceColor));
    }

    public AprilTagDetectionAction(OpModeUtilities opModeUtilities, Turret turret, AllianceColor allianceColor, AprilTagCamera camera) {
        this.opModeUtilities = opModeUtilities;
        this.turret = turret;
        this.allianceColor = allianceColor;
        this.camera = camera;
        this.camera.start();
        // Newest exposure from AprilTagCalibrationAction's files; none = the camera's default.
        if (camera instanceof LimelightAprilTagCamera) ((LimelightAprilTagCamera) camera).applySavedExposure();
    }

    public AprilTagCamera getCamera() {
        return camera;
    }

    public OpModeUtilities getOpModeUtilities() {
        return opModeUtilities;
    }

    /**
     * Turn the camera on or off (autos switch it off between viewpoints to save the Limelight and the CPU).
     * Only talks to the camera when the state really changes. Turning it back on forgets the old frames.
     * synchronized: called from the main loop while update() runs on the vision thread.
     */
    public synchronized void setEnabled(boolean enabled) {
        if (enabled == this.enabled) return;
        this.enabled = enabled;
        if (enabled) {
            clearWindow();
            cameraOnNanos = System.nanoTime();
            camera.start();
        } else {
            camera.stop();
            // Nobody is watching any more: don't leave the HIVE blocked forever. The up Cell is already where a swing ends.
            SharedData.setHiveTipping(false);
        }
        KLog.d(TAG, () -> "event=camera enabled=" + enabled);
    }

    public synchronized boolean isEnabled() {
        return enabled;
    }

    @Override
    protected synchronized void update() {
        // Action only logs "STARTED" until a subclass sets this; this runs every 10 ms, so without it the
        // STARTED spam evicts every other log from logcat.
        hasStarted = true;
        if (!enabled) return;

        // Odometry was reset: offsets measured before the jump would count the correction twice.
        int jumpCount = SharedData.getOdometryJumpCount();
        if (jumpCount != seenOdometryJumpCount) {
            seenOdometryJumpCount = jumpCount;
            clearWindow();
            SharedData.clearLimelightFix();
            KLog.d(TAG, "event=windowCleared reason=odometryJump");
        }

        // The thread polls every 10 ms but the Limelight is slower: skip a frame we already handled.
        long frameId = camera.getLatestFrameId();
        boolean cameraKnowsFrames = frameId != -1;
        if (cameraKnowsFrames && frameId == lastFrameId) return;
        lastFrameId = frameId;

        long now = System.nanoTime();
        boolean turretMoving = turret != null && turret.isMoving();
        boolean frameSaysSomething = false;
        List<TagObservation> observations = camera.getLatestObservations();
        if (!observations.isEmpty()) {
            Position odometry = SharedData.getOdometryWheelIMUPosition();
            HiveTagLocalizer.Fix fix = HiveTagLocalizer.solve(observations, odometry.getTheta(), turret.getAngleRad(), allianceColor);
            frameSaysSomething = fix.tagsUsed > 0 || fix.tipping;
            if (frameSaysSomething) {
                // No turret encoder: mid-swing, the commanded angle is not where the camera points, so that position is not kept.
                boolean positionUsable = fix.robot != null && !turretMoving;
                addToWindow(fix, positionUsable, now, odometry);
                if (positionUsable) publishPosition(now, fix, odometry);
            }
        }
        // Every new frame, even one without our tags, so old frames (and an old "tipping") age out.
        // A camera that cannot number its frames gets no "no tags" reading: a dead one would look the same.
        updateHiveState(now, cameraKnowsFrames, frameSaysSomething, turretMoving);
    }

    // ---- Sliding window: the last HIVE_WINDOW_FRAMES frames, at most HIVE_WINDOW_MAX_AGE_MS old ----

    /** Put one frame into the window. Package-private for AprilTagDetectionActionWindowTest. */
    void addToWindow(HiveTagLocalizer.Fix fix, boolean positionUsable, long nowNanos, Position odometryAtFrame) {
        windowUpCell[nextSlot] = fix.upCell;
        windowTipping[nextSlot] = fix.tipping;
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
        framesInWindow = 0;
        nextSlot = 0;
        lastFrameId = -1;
    }

    /** True if slot i is recent enough to count (a frame from before the robot looked away does not). */
    private boolean isFresh(int i, long nowNanos) {
        return (nowNanos - windowNanos[i]) / 1e6 <= AprilTagConfig.HIVE_WINDOW_MAX_AGE_MS;
    }

    /** The CELL that wins the window, or null if none wins. */
    HiveTagLocalizer.Cell windowUpCell(long nowNanos) {
        int framesSayA = 0;
        int framesSayB = 0;
        for (int i = 0; i < framesInWindow; i++) {
            if (!isFresh(i, nowNanos)) continue;
            if (windowUpCell[i] == HiveTagLocalizer.Cell.A) framesSayA++;
            if (windowUpCell[i] == HiveTagLocalizer.Cell.B) framesSayB++;
        }
        if (framesSayA >= AprilTagConfig.HIVE_WINDOW_MIN_AGREE && framesSayB == 0) return HiveTagLocalizer.Cell.A;
        if (framesSayB >= AprilTagConfig.HIVE_WINDOW_MIN_AGREE && framesSayA == 0) return HiveTagLocalizer.Cell.B;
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
     * Package-private for AprilTagDetectionActionWindowTest (made-up clock).
     */
    void updateHiveState(long nowNanos, boolean realFrame, boolean frameHadTags, boolean turretMoving) {
        HiveTagLocalizer.Cell winner = windowUpCell(nowNanos);
        boolean tipping = windowTipping(nowNanos);
        if (frameHadTags) lastTagFrameNanos = nowNanos;
        if (turretMoving) lastTurretMovingNanos = nowNanos;
        if (tipping) lastTippingNanos = nowNanos;
        if (realFrame) SharedData.setHiveFrameNanos(nowNanos); // the camera is alive

        // What is on SharedData now: our own last answer, or the OpMode's start assumption.
        HiveTagLocalizer.Cell was = SharedData.getHiveUpCell();
        SharedData.HiveUpCellSource wasSource = SharedData.getHiveUpCellSource();
        boolean wasTipping = SharedData.isHiveTipping();
        HiveTagLocalizer.Cell lookCell = SharedData.getHiveLookCell(); // Cell first, then its start (see SharedData)
        long lookStartNanos = SharedData.getHiveLookStartNanos();

        HiveTagLocalizer.Cell up = was;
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
            HiveTagLocalizer.Cell nowUp = up;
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
    private boolean lookCellInRange(HiveTagLocalizer.Cell lookCell) {
        Point target = lookCell == HiveTagLocalizer.Cell.A ? ShooterConfig.TARGET_POINT_1 : ShooterConfig.TARGET_POINT_2;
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
            if (windowUpCell[i] == HiveTagLocalizer.Cell.A) a++;
            if (windowUpCell[i] == HiveTagLocalizer.Cell.B) b++;
            if (windowTipping[i]) t++;
        }
        return "window(fresh=" + fresh + " A=" + a + " B=" + b + " tip=" + t + ")";
    }

    private void publishPosition(long nowNanos, HiveTagLocalizer.Fix frameFix, Position odometryAtFrame) {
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
