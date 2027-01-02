package org.firstinspires.ftc.teamcode.kalipsorobotics.utilities;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OdometryConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.SOTMConfig;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.BallInformation;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.VisionRecognition;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.VisionPose;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterInterpolationConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.OdometrySensorCombinations;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometrySnapshot;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.beambreak.BeamBreakData;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Objects;
import java.util.function.Supplier;

public class SharedData {

    private static final Position odometryWheelIMUPosition = new Position(0, 0, 0);

    /** Returns a defensive copy. Safe for storing or mutating. */
    public static Position getOdometryWheelIMUPosition() {
        return new Position(odometryWheelIMUPosition);
    }

    /** Returns a direct reference - zero allocation. Use only for read-only access within a single loop iteration. */
    public static Position peekOdometryWheelIMUPosition() {
        return odometryWheelIMUPosition;
    }
    /** Records the pose as of now. Resets and externally-set poses enter the history as a jump. */
    public static void setOdometryWheelIMUPosition(Position position) {
        setOdometryWheelIMUPosition(position, System.nanoTime());
    }

    /** sampleNanos is when the sensors behind this pose were read (System.nanoTime()). */
    public static void setOdometryWheelIMUPosition(Position position, long sampleNanos) {
        setOdometryWheelIMUPosition(position, sampleNanos, null);
    }

    /**
     * Odometry thread: the pose and its prediction (PosePredictor) together. Every other writer (rezero, start pose) goes
     * through the overloads above, which drop the prediction: it was made from the pose before the jump.
     */
    public static void setOdometryWheelIMUPosition(Position position, long sampleNanos, Position predicted) {
        odometryWheelIMUPosition.reset(position);
        predictedPosition = predicted;
        odometryWheelIMUPositionHistory.record(sampleNanos, position);
        targetCheckCounter++;
        if (targetCheckCounter >= ShooterConfig.TARGET_CHECK_EVERY_N_LOOPS) {
            targetCheckCounter = 0;
            targetPoint = pickTargetPoint(position.getY(), targetPoint);
        }
    }

    // Replaced whole, never changed, so a reader never mixes two samples. null = no prediction for the latest pose.
    private static volatile Position predictedPosition = null;

    /** Where the robot will be OdometryConfig.PREDICTION_MS after the latest sample (a copy), or null: switched off, or none yet. */
    public static Position getPredictedPosition() {
        Position predicted = predictedPosition;
        return OdometryConfig.USE_PREDICTED_POSE && predicted != null ? new Position(predicted) : null;
    }

    /** The pose the turret and shooter aim from: the predicted one while OdometryConfig.USE_PREDICTED_POSE is on, else the real one. A copy. */
    public static Position getAimPosition() {
        Position predicted = getPredictedPosition();
        return predicted != null ? predicted : getOdometryWheelIMUPosition();
    }

    // ---- Hive Cell target: the one place that picks which Cell the shooter and turret aim at ----

    private static volatile Point targetPoint = null;
    private static int targetCheckCounter = 0;

    /**
     * The Hive Cell on the robot's end of the Hive: ShooterConfig.TARGET_POINT_1 (Cell A) when robot y is above
     * ShooterConfig.TARGET_SWITCH_Y_MM, TARGET_POINT_2 (Cell B) below it. Re-checked every ShooterConfig.TARGET_CHECK_EVERY_N_LOOPS odometry updates. Same numbers for
     * RED and BLUE: each alliance has its own frame (FieldConfig), so there is no polarity flip.
     */
    public static Point getTargetPoint() {
        Point target = targetPoint;
        if (target == null) { // nothing picked yet this OpMode: pick now from the current pose
            target = pickTargetPoint(odometryWheelIMUPosition.getY(), null);
            targetPoint = target;
        }
        return target;
    }

    /** Keeps the current Cell inside the deadband around the switch line. */
    private static Point pickTargetPoint(double robotY, Point current) {
        double switchY = ShooterConfig.TARGET_SWITCH_Y_MM;
        double deadband = ShooterConfig.TARGET_SWITCH_DEADBAND_MM;
        if (robotY > switchY + deadband) return ShooterConfig.TARGET_POINT_1;
        if (robotY < switchY - deadband) return ShooterConfig.TARGET_POINT_2;
        if (current != null) return current;
        return robotY >= switchY ? ShooterConfig.TARGET_POINT_1 : ShooterConfig.TARGET_POINT_2;
    }

    private static final PositionHistory odometryWheelIMUPositionHistory = new PositionHistory(128);

    /**
     * Pose at a past time, e.g. a camera frame's captureTimeNanos. Null if that is older than the
     * history; callers should then fall back to the latest pose and log it.
     */
    public static Position getOdometryWheelIMUPositionAt(long nanos) {
        return odometryWheelIMUPositionHistory.at(nanos);
    }
    /** Fitted v/a over the last windowMs of odometry. Null if no samples yet. */
    public static PositionHistory.Motion getOdometryWheelIMUMotion(long windowMs) {
        return odometryWheelIMUPositionHistory.fit(windowMs * 1_000_000L);
    }

    /** Worked out on the first get, so it costs nothing while SOTM, kA and auto fire are all off. */
    private static class LazyMotion {
        private final Supplier<PositionHistory.Motion> source;
        private volatile PositionHistory.Motion motion = null;

        LazyMotion(Supplier<PositionHistory.Motion> source) {
            this.source = source;
        }

        PositionHistory.Motion get() {
            PositionHistory.Motion m = motion;
            if (m == null) motion = m = source.get(); // two threads at once both get the same answer
            return m;
        }
    }

    private static volatile LazyMotion shotMotion = null;

    /** Pose and board-measured velocity of one OctoQuad read. source must only use values captured at that read. */
    public static void setShotMotion(Supplier<PositionHistory.Motion> source) {
        shotMotion = source == null ? null : new LazyMotion(source);
    }

    /**
     * Robot velocity for aiming and shooting (SOTM, shooter feedforward): the OctoQuad's own pod velocities, or without an
     * OctoQuad a fit over the pose history. Null if no samples yet.
     */
    public static PositionHistory.Motion getShotMotion() {
        LazyMotion board = shotMotion;
        return board != null ? board.get() : getFittedShotMotion();
    }

    /** Velocity from the change in pose. Also logged next to the board's, to check one with the other. */
    public static PositionHistory.Motion getFittedShotMotion() {
        return odometryWheelIMUPositionHistory.fitVelocity((long) (SOTMConfig.MOTION_FIT_WINDOW_MS * 1e6));
    }

    /** Blocks until odometry records a sample newer than afterNanos, or timeoutMs passes. */
    public static boolean awaitOdometrySampleAfter(long afterNanos, long timeoutMs) throws InterruptedException {
        return odometryWheelIMUPositionHistory.awaitNewer(afterNanos, timeoutMs);
    }

    private static volatile SOTM.Solution sotmSolution = null;
    private static volatile int sotmActiveGoal = 0;

    public static SOTM.Solution getSOTMSolution() {
        return sotmSolution;
    }
    public static void setSOTMSolution(SOTM.Solution solution) {
        sotmSolution = solution;
    }
    public static int getSOTMActiveGoal() {
        return sotmActiveGoal;
    }
    public static void setSOTMActiveGoal(int goalIndex) {
        sotmActiveGoal = goalIndex;
    }

    public static void resetOdometryWheelIMUPosition() {
        odometryWheelIMUPosition.reset(new Position(0, 0, 0));
        predictedPosition = null;
        targetPoint = null; // re-picked from the new pose on the next getTargetPoint()
    }


    private static final Position odometryWheelPosition = new Position(0, 0, 0);

    public static Position getOdometryWheelPosition() {
        return new Position(odometryWheelPosition);
    }
    public static void setOdometryWheelPosition(Position position) {
        odometryWheelPosition.reset(position);
    }
    public static void resetOdometryWheelPosition() {
        odometryWheelPosition.reset(new Position(0, 0, 0));
    }



    private static final HashMap<OdometrySensorCombinations, OdometrySnapshot> odometryPositionMap = new HashMap<>();
    public static HashMap<OdometrySensorCombinations, OdometrySnapshot> getOdometryPositionMap() {
        return new HashMap<>(odometryPositionMap);
    }
    public static void setOdometryPositionMap(HashMap<OdometrySensorCombinations, OdometrySnapshot> odometryPositionMap) {
        SharedData.odometryPositionMap.putAll(odometryPositionMap);
    }


    // Latest HIVE-tag fix (AprilTagDetectionAction). Written by the vision thread, read by the main loop.
    private static final Position limelightGlobalPosition = new Position(0, 0, 0);
    private static volatile long limelightFixNanos = 0;
    public static synchronized Position getLimelightGlobalPosition() {
        return new Position(limelightGlobalPosition);
    }
    public static synchronized void setLimelightGlobalPosition(Position position) {
        limelightGlobalPosition.reset(position);
        limelightFixNanos = System.nanoTime();
    }

    // How far odometry was off when the last fix was published (fix minus odometry, x/y). A rezero adds this to the
    // pose NOW, so a fix published while driving does not snap the robot back to where it was.
    private static double limelightOffsetX = 0;
    private static double limelightOffsetY = 0;
    private static double limelightOffsetThetaRad = Double.NaN; // tag heading minus odometry heading, NaN = no heading
    /** Publishes the fix and its offset from odometry together (same timestamp). No heading. */
    public static synchronized void setLimelightFix(Position fix, double offsetX, double offsetY) {
        setLimelightFix(fix, offsetX, offsetY, Double.NaN);
    }
    /** Same, with the heading offset (tag heading minus odometry heading, rad; NaN = the tags gave no heading). */
    public static synchronized void setLimelightFix(Position fix, double offsetX, double offsetY, double offsetThetaRad) {
        setLimelightGlobalPosition(fix);
        limelightOffsetX = offsetX;
        limelightOffsetY = offsetY;
        limelightOffsetThetaRad = offsetThetaRad;
    }
    /** Heading offset of the last fix in rad (add to odometry heading), NaN if that fix had no heading. */
    public static synchronized double getLimelightHeadingOffsetRad() {
        return limelightOffsetThetaRad;
    }
    /** {offsetX, offsetY} of the last fix; check getLimelightFixAgeMs() first. */
    public static synchronized double[] getLimelightOffset() {
        return new double[]{limelightOffsetX, limelightOffsetY};
    }
    /** Forget the last fix (after odometry jumps its offset is wrong): the fix age goes back to +Infinity. */
    public static synchronized void clearLimelightFix() {
        limelightFixNanos = 0;
        limelightOffsetX = 0;
        limelightOffsetY = 0;
        limelightOffsetThetaRad = Double.NaN;
    }

    // Bumped by every odometry reset (Limelight or corner), so the vision window drops offsets measured before the jump.
    private static volatile int odometryJumpCount = 0;
    public static void noteOdometryJump() {
        odometryJumpCount++;
    }
    public static int getOdometryJumpCount() {
        return odometryJumpCount;
    }
    /** Age of the last HIVE-tag fix in ms, or infinity if there never was one. */
    public static double getLimelightFixAgeMs() {
        return limelightFixNanos == 0 ? Double.POSITIVE_INFINITY : (System.nanoTime() - limelightFixNanos) / 1e6;
    }

    // ---- Vision pose (spec 007): the median of the tag samples taken while parked. Written by HiveStateDetectionAction. ----
    private static volatile VisionPose visionPose = null;
    private static volatile long visionPoseNanos = 0;
    private static volatile boolean clearVisionWindowRequested = false;

    public static void setVisionPose(VisionPose pose, long nanos) {
        visionPose = pose;
        visionPoseNanos = nanos;
    }
    /** The newest vision pose (immutable), or null when none was published yet. */
    public static VisionPose getVisionPose() {
        return visionPose;
    }
    /** System.nanoTime() when getVisionPose() was published. */
    public static long getVisionPoseNanos() {
        return visionPoseNanos;
    }
    /** Ask the vision thread to forget its samples (it clears on its next frame). */
    public static void clearVisionWindow() {
        clearVisionWindowRequested = true;
    }
    /** Vision thread: true once per clearVisionWindow() call. */
    public static boolean consumeClearVisionWindow() {
        boolean was = clearVisionWindowRequested;
        clearVisionWindowRequested = false;
        return was;
    }

    // ---- Goal state: what vision believes about our Hive. Set by AprilTagDetectionAction, read by everything else. ----

    /** Where hiveUpCell came from. */
    public enum HiveUpCellSource {
        NONE,     // nothing known (TeleOp before the first sighting)
        ASSUMED,  // the OpMode's start assumption, never confirmed
        SEEN,     // the camera agreed on this Cell's tags
        NO_TAGS,  // a look at the other Cell saw frames but none of its tags: that Cell is down
        TIP       // a tip was seen: the Cell opposite the one up before it
    }

    // Best answer for which Cell is up. While tipping it is already the Cell that will be up (a tip only goes one way),
    // so movement code only ever reads hiveUpCell and never has to look at tipping to decide where to shoot.
    private static volatile HiveStateDetectionAction.Cell hiveUpCell = null;
    private static volatile HiveUpCellSource hiveUpCellSource = HiveUpCellSource.NONE;
    private static volatile boolean hiveTipping = false;
    private static volatile long hiveReadingNanos = 0; // the camera last gave a real answer (SEEN or NO_TAGS), 0 = never
    private static volatile long hiveFrameNanos = 0;   // the camera last delivered a new frame, tags or not, 0 = never

    public static void setHiveUpCell(HiveStateDetectionAction.Cell cell, HiveUpCellSource source) {
        hiveUpCell = cell;
        hiveUpCellSource = source;
    }

    /** Null only before anything is known. */
    public static HiveStateDetectionAction.Cell getHiveUpCell() {
        return hiveUpCell;
    }

    public static HiveUpCellSource getHiveUpCellSource() {
        return hiveUpCellSource;
    }

    public static void setHiveTipping(boolean tipping) {
        hiveTipping = tipping;
    }

    /** True while the Hive is moving (tipping). Path planning blocks the space under the Hive while it is true. */
    public static boolean isHiveTipping() {
        return hiveTipping;
    }

    public static void setHiveReadingNanos(long nanos) {
        hiveReadingNanos = nanos;
    }

    /** When the camera last gave a real answer about the up Cell (System.nanoTime()), 0 = never. */
    public static long getHiveReadingNanos() {
        return hiveReadingNanos;
    }

    /** Age of the last real camera answer (seen, or no tags during a look) in ms, infinity if there never was one. */
    public static double getHiveUpCellAgeMs() {
        return hiveReadingNanos == 0 ? Double.POSITIVE_INFINITY : (System.nanoTime() - hiveReadingNanos) / 1e6;
    }

    public static void setHiveFrameNanos(long nanos) {
        hiveFrameNanos = nanos;
    }

    /** Age of the last new HIVE camera frame in ms, or infinity if there never was one. */
    public static double getHiveCameraFrameAgeMs() {
        return hiveFrameNanos == 0 ? Double.POSITIVE_INFINITY : (System.nanoTime() - hiveFrameNanos) / 1e6;
    }

    /** Forget the goal state. Statics outlive an OpMode, so without this a new match starts with the last one's up Cell. */
    public static void resetHiveState() {
        hiveUpCell = null;
        hiveUpCellSource = HiveUpCellSource.NONE;
        hiveTipping = false;
        hiveReadingNanos = 0;
        hiveFrameNanos = 0;
        stopHiveLook();
    }

    /** Forget the goal state and start from an assumption (e.g. Cell A up: the partner has not tipped yet). */
    public static void resetHiveState(HiveStateDetectionAction.Cell assumedUp) {
        resetHiveState();
        setHiveUpCell(assumedUp, HiveUpCellSource.ASSUMED);
    }

    // ---- Hive look: the auto says "the camera is pointed at this Cell, tell me if it is down". ----
    // Only during a look may vision read "frames but no tags" as "this Cell is down"; anywhere else the tags may just be
    // out of range or blocked. Written by the main loop, read by the vision thread. The start time is written before
    // the Cell and read after it, so vision never pairs a new Cell with an older start.
    private static volatile HiveStateDetectionAction.Cell hiveLookCell = null;
    private static volatile long hiveLookStartNanos = 0;

    /** The turret (camera) now points at this Cell. */
    public static void startHiveLook(HiveStateDetectionAction.Cell cell) {
        hiveLookStartNanos = System.nanoTime();
        hiveLookCell = cell;
    }

    public static void stopHiveLook() {
        hiveLookCell = null;
    }

    /** The Cell being looked at, or null when no look is on. */
    public static HiveStateDetectionAction.Cell getHiveLookCell() {
        return hiveLookCell;
    }

    public static long getHiveLookStartNanos() {
        return hiveLookStartNanos;
    }


    private static long unhealthyCounter = 0;
    public static long getUnhealthyCounter() {
        return unhealthyCounter;
    }
    public static void setUnhealthyCounter(long unhealthyCounter) {
        SharedData.unhealthyCounter = unhealthyCounter;
    }


    //For transfer between Auto and TeleOp
    private static AllianceColor allianceColor = AllianceColor.RED;

    public static AllianceColor getAllianceColor() {
        return allianceColor;
    }

    public static void setAllianceColor(AllianceColor allianceColor) {
        SharedData.allianceColor = allianceColor;
    }

    private static final Velocity odometryWheelVelocity = new Velocity(0, 0, 0);

    public static Velocity getOdometryWheelVelocity() {
        return new Velocity(odometryWheelVelocity);
    }
    public static void setOdometryWheelVelocity(Velocity velocity) {
        odometryWheelVelocity.reset(velocity);
    }
    public static void resetOdometryWheelVelocity() {
        odometryWheelVelocity.reset(new Velocity(0, 0, 0));
    }

    private static final Velocity odometryWheelIMUVelocity = new Velocity(0, 0, 0);

    /** Returns a defensive copy. Safe for storing or mutating. */
    public static Velocity getOdometryWheelIMUVelocity() {
        return new Velocity(odometryWheelIMUVelocity);
    }

    /** Returns a direct reference - zero allocation. Use only for read-only access within a single loop iteration. */
    public static Velocity peekOdometryWheelIMUVelocity() {
        return odometryWheelIMUVelocity;
    }
    public static void setOdometryWheelIMUVelocity(Velocity velocity) {
        odometryWheelIMUVelocity.reset(velocity);
    }
    public static void resetOdometryWheelIMUVelocity() {
        odometryWheelIMUVelocity.reset(new Velocity(0, 0, 0));
    }

    // Flywheel, for the aim log (AimLog). NaN until ShooterRun has run in this OpMode.
    private static volatile double shooterTargetRPS = Double.NaN, shooterRPS = Double.NaN;

    public static void setShooterRPS(double targetRPS, double currentRPS) {
        shooterTargetRPS = targetRPS;
        shooterRPS = currentRPS;
    }
    public static double getShooterTargetRPS() {
        return shooterTargetRPS;
    }
    public static double getShooterRPS() {
        return shooterRPS;
    }

    private static volatile double voltage = ShooterInterpolationConfig.DEFAULT_VOLTAGE;
    public static double getVoltage() {
        return voltage;
    }
    public static void setVoltage(double newVoltage) {
        voltage = newVoltage;
    }

    private static long lastVoltageReadMs = 0;
    /**
     * Re-reads the battery voltage at most every 500 ms (an I2C/Lynx read is slow). Called from both
     * KOpMode.updateActions (TeleOp) and Shooter.goToRPS (every flywheel loop, so autos that never call
     * updateActions still get KMotor.voltageScale compensation).
     */
    public static void refreshVoltage(HardwareMap hardwareMap) {
        long now = System.currentTimeMillis();
        if (now - lastVoltageReadMs < 500) {
            return;
        }
        lastVoltageReadMs = now;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            voltage = sensor.getVoltage();
            return;
        }
    }


    private static volatile List<VisionRecognition> pollenNectarDetections = new ArrayList<>();
    private static volatile long pollenNectarDetectionsTimeMs = 0;


    public static void setPollenNectarDetections(List<VisionRecognition> pollenNectarDetections) {
        SharedData.pollenNectarDetections = new ArrayList<>(pollenNectarDetections);
        pollenNectarDetectionsTimeMs = System.currentTimeMillis();
    }


    public static List<VisionRecognition> getPollenNectarDetections() {
        return new ArrayList<>(pollenNectarDetections);
    }


    public static long getPollenNectarDetectionsTimeMs() {
        return pollenNectarDetectionsTimeMs;
    }


    public static void resetPollenNectarDetections() {
        pollenNectarDetections = new ArrayList<>();
        pollenNectarDetectionsTimeMs = 0;
    }

    /** What one Cell of OUR Hive is doing: standing up, down, or swinging between the two. */
    public enum CellState { UP, DOWN, TIPPING }

    /** State of Cell A (the +y Cell), as the Limelight would sense it. null = nothing senses it. Cell B is the opposite (TIPPING stays TIPPING). */
    private static volatile CellState cellAState = null;

    public static void setCellAState(CellState state) {
        SharedData.cellAState = state;
    }

    public static CellState getCellAState() {
        return cellAState;
    }

    private static volatile List<BallInformation> ballInformation = new ArrayList<>();
    private static volatile long ballInformationTimeMs = 0;

    /** Balls from the latest raytraced frame, field frame in mm. Published every frame, empty included. */
    public static void setBallInformation(List<BallInformation> balls) {
        SharedData.ballInformation = new ArrayList<>(balls);
        ballInformationTimeMs = System.currentTimeMillis();
    }

    public static List<BallInformation> getBallInformation() {
        return new ArrayList<>(ballInformation);
    }

    public static long getBallInformationTimeMs() {
        return ballInformationTimeMs;
    }

    public static void resetBallInformation() {
        ballInformation = new ArrayList<>();
        ballInformationTimeMs = 0;
    }

    private static volatile BeamBreakData beamBreakData = BeamBreakData.UNKNOWN;

    /**
     * How many balls the robot is holding, per the beam breaks. Published by BeamBreakArray every
     * time it is updated, which BeamBreakCountAction does once per loop.
     *
     * The snapshot is immutable and swapped in with one volatile write, so a subscriber on any
     * thread always reads a count and an occupancy pattern that came from the same sensor pass.
     * Never BeamBreakData.UNKNOWN once something has polled; check hasData() or isFresh() before
     * acting on it, since statics outlive an OpMode and the first reader of a new match could
     * otherwise see the last match's count.
     */
    public static BeamBreakData getBeamBreakData() {
        return beamBreakData;
    }

    public static void setBeamBreakData(BeamBreakData data) {
        beamBreakData = data == null ? BeamBreakData.UNKNOWN : data;
    }

    /** Shortcut for the common case. Returns 0 when nothing has been published yet. */
    public static int getBallCount() {
        return beamBreakData.getCount();
    }

    public static void resetBeamBreakData() {
        beamBreakData = BeamBreakData.UNKNOWN;
    }

    private static Point targetClusterXY = null;

    public static Point getTargetClusterXY() {
        return targetClusterXY;
    }

    public static void setTargetClusterXY(Point xy) {
        targetClusterXY = xy;
    }

    // ---- Raw sensor layer (spec 004): facts as hardware reports them; see RawSensors ----
    // Separate from the pose estimate above. Four immutable slots, swapped whole, never null.
    // Board slots from one read share seq: re-read until the seq values you need match.
    // HubImu has its own seq: match it to board data by tNanos. Don't compare seq across resetRawSensors().
    // Writer: the odometry thread only (documented, not enforced). No conversion happens here.

    private static volatile RawSensors.PodCounts podCounts = RawSensors.PodCounts.EMPTY;
    private static volatile RawSensors.OctoImu octoImu = RawSensors.OctoImu.EMPTY;
    private static volatile RawSensors.OctoLocalizer octoLocalizer = RawSensors.OctoLocalizer.EMPTY;
    private static volatile RawSensors.HubImu hubImu = RawSensors.HubImu.EMPTY;

    /** Never null, immutable, hold freely. EMPTY until the first publish. */
    public static RawSensors.PodCounts getPodCounts() {
        return podCounts;
    }

    /** Never null, immutable, hold freely. EMPTY until the first publish. */
    public static RawSensors.OctoImu getOctoImu() {
        return octoImu;
    }

    /** Never null, immutable, hold freely. EMPTY until the first publish. */
    public static RawSensors.OctoLocalizer getOctoLocalizer() {
        return octoLocalizer;
    }

    /** Never null, immutable, hold freely. EMPTY until the first publish. */
    public static RawSensors.HubImu getHubImu() {
        return hubImu;
    }

    /** Odometry thread only. Null throws NullPointerException. */
    public static void setPodCounts(RawSensors.PodCounts sample) {
        podCounts = Objects.requireNonNull(sample, "PodCounts");
    }

    /** Odometry thread only. Null throws NullPointerException. */
    public static void setOctoImu(RawSensors.OctoImu sample) {
        octoImu = Objects.requireNonNull(sample, "OctoImu");
    }

    /** Odometry thread only. Null throws NullPointerException. */
    public static void setOctoLocalizer(RawSensors.OctoLocalizer sample) {
        octoLocalizer = Objects.requireNonNull(sample, "OctoLocalizer");
    }

    /** Odometry thread only. Null throws NullPointerException. */
    public static void setHubImu(RawSensors.HubImu sample) {
        hubImu = Objects.requireNonNull(sample, "HubImu");
    }

    /**
     * All four raw slots back to EMPTY. Safe any time; belongs first in startOdometry, every time,
     * before the odometry thread starts. Called first in OpModeUtilities.startOdometry (spec 005).
     * Raw facts are per-read, so nothing is lost.
     */
    public static void resetRawSensors() {
        podCounts = RawSensors.PodCounts.EMPTY;
        octoImu = RawSensors.OctoImu.EMPTY;
        octoLocalizer = RawSensors.OctoLocalizer.EMPTY;
        hubImu = RawSensors.HubImu.EMPTY;
        shotMotion = null;
        predictedPosition = null; // the last OpMode's speed
        setShooterRPS(Double.NaN, Double.NaN);
    }
}
