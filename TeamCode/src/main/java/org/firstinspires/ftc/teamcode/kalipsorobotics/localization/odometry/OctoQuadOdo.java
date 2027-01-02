package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.odometry;

import android.os.SystemClock;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OdometryConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.PosePredictor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.OdometrySensorCombinations;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometryComparer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.filters.ExponentialVelocityFiltering;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometrySnapshot;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.HashMap;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OdometryConfig.alphaLinear;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OdometryConfig.alphaTheta;

/**
 * Drop-in for {@link DriveEncoderOdo} that reads the pods and gyro through the OctoQuad and moves the pose with
 * {@link WheelAndHeadingVote}: x/y from the pods, heading from the OctoQuad gyro (a vote with the hub IMU if one is set).
 * Same shape: singleton, {@code updateAll()}/{@code update()}, publishes to the WHEEL_IMU
 * SharedData slot, so every consumer (DriveAction, PurePursuit, turret, resets) is unchanged.
 * Switching an OpMode is {@code DriveEncoderOdo -> OctoQuadOdo}; {@code OpModeUtilities
 * .runOdometryExecutorService} has an overload for it.
 *
 * Like DriveEncoderOdo, each tick starts from the previous pose in SharedData and adds a delta, so
 * ResetOdometryToPos / ResetOdometryToLimelight and the auto start pose work without ever
 * writing to the board. The board's own x/y is only published raw and compared, never driven with.
 *
 * The board is configured and its IMU calibrated only on a FRESH instance (robot must be still).
 * A reused instance (Auto -> TeleOp) leaves the board alone so its heading carries over.
 * A missing board or failed calibration throws from getInstance, failing the OpMode at init.
 */
public class OctoQuadOdo {

    private static OctoQuadOdo single_instance = null;

    private OpModeUtilities opModeUtilities;
    private OctoQuad board;

    private final OctoQuad.LocalizerDataBlock localizerData = new OctoQuad.LocalizerDataBlock();
    private final OctoQuad.EncoderDataBlock encoderData = new OctoQuad.EncoderDataBlock();
    private final OctoConfig.Pose boardPose = new OctoConfig.Pose();

    private final OdometrySnapshot wheelIMUSnapshot = new OdometrySnapshot();
    private final HashMap<OdometrySensorCombinations, OdometrySnapshot> odometrySnapshotMap =
            new HashMap<>();
    private final ExponentialVelocityFiltering emaWheelIMU =
            new ExponentialVelocityFiltering(alphaLinear, alphaTheta);

    private long prevTime;
    private long unhealthyCounter = 0;

    // Raw slot writer (spec 005). seq counts every published board read, valid or not, and keeps
    // counting across an auto -> TeleOp reuse. The hub gyro has its own seq.
    private long rawSeq, hubSeq;
    private volatile IMUModule hubImu;
    // Spec 008: optional side-by-side comparison; null in match OpModes (no extra math, no I/O).
    private volatile OdometryComparer comparer;
    private static final String VOTE_TAG = "Robot_HeadingVote";
    private final WheelAndHeadingVote method = new WheelAndHeadingVote();
    private char lastSource = 'o';
    private boolean lastHubValid;

    /** The pose this class last wrote, to spot other writers (rezeroes) for the comparer. */
    private Position lastWritten;

    /** One valid executor tick, for timing diagnostics. Immutable. Board facts are not here: they
     *  live in the SharedData raw slots (getPodCounts / getOctoImu / getOctoLocalizer, spec 005). */
    public static final class Tick {
        public final long count;
        public final Position pose;
        /** Time since the previous valid tick started, and time spent in the combined board read
         *  only (the hub gyro read comes after and is not included). */
        public final double intervalMs, readMs;

        Tick(long count, Position pose, double intervalMs, double readMs) {
            this.count = count;
            this.pose = pose;
            this.intervalMs = intervalMs;
            this.readMs = readMs;
        }
    }

    private volatile Tick lastTick;
    private long tickCount;
    private long lastTickNanos;

    private OctoQuadOdo(OpModeUtilities opModeUtilities, Position startPosMMRad) {
        KLog.d("Octoquad_debug_OpMode_Transfer", "New Instance");
        this.opModeUtilities = opModeUtilities;
        initBoard();

        wheelIMUSnapshot.setCurrentPosition(startPosMMRad);
        wheelIMUSnapshot.setCurrentVelocity(new Velocity(0, 0, 0), 0);
        odometrySnapshotMap.put(OdometrySensorCombinations.WHEEL_IMU, wheelIMUSnapshot);

        SharedData.setOdometryPositionMap(odometrySnapshotMap);
        SharedData.setOdometryWheelIMUPosition(wheelIMUSnapshot.getCurrentPosition());

        boolean ok = readBoard();
        for (int i = 0; i < 4 && !ok; i++) ok = readBoard(); // one bad read must not fail the init
        if (!ok) {
            throw new IllegalStateException("OctoQuad returned invalid data right after calibration");
        }
        // Seeded here, so a nudge between init and the first tick still counts.
        method.update(RawSensors.PodCounts.from(encoderData, 0, System.nanoTime()),
                RawSensors.OctoImu.from(localizerData, 0, System.nanoTime()), RawSensors.HubImu.EMPTY);
        prevTime = SystemClock.elapsedRealtime();
    }

    public static synchronized OctoQuadOdo getInstance(OpModeUtilities opModeUtilities) {
        return getInstance(opModeUtilities, new Position(0, 0, 0));
    }

    public static synchronized OctoQuadOdo getInstance(OpModeUtilities opModeUtilities, Position startPosMMRad) {
        if (single_instance == null) {
            single_instance = new OctoQuadOdo(opModeUtilities, startPosMMRad);
        } else {
            KLog.d("Octoquad_debug_OpMode_Transfer", () -> "Reuse Instance" + single_instance);
            single_instance.opModeUtilities = opModeUtilities;
            single_instance.board = lookUpBoard(opModeUtilities);
        }
        return single_instance;
    }

    public static synchronized OctoQuadOdo getInstance(OpModeUtilities opModeUtilities,
                                                       double startXMM, double startYMM, double startThetaRad) {
        return getInstance(opModeUtilities, new Position(startXMM, startYMM, startThetaRad));
    }

    public static void setInstanceNull() {
        single_instance = null;
    }

    private static OctoQuad lookUpBoard(OpModeUtilities opModeUtilities) {
        try {
            return opModeUtilities.getHardwareMap().get(OctoQuad.class, OctoConfig.HARDWARE_NAME);
        } catch (RuntimeException e) {
            throw new IllegalStateException("OctoQuad '" + OctoConfig.HARDWARE_NAME
                    + "' not found in the RC config", e);
        }
    }

    /** Push constants, then zero the localizer and calibrate the IMU. Robot must be still. */
    private void initBoard() {
        board = lookUpBoard(opModeUtilities);
        OctoConfig.apply(board);
        String error = OctoConfig.calibrateImu(board,
                () -> opModeUtilities.getOpMode().isStopRequested(), null);
        if (error != null) {
            throw new IllegalStateException("OctoQuad: " + error);
        }
    }

    /** One combined read (localizer + all encoders). False (and a counted failure) if either block is
     *  invalid: the pose needs the pods and the gyro of the same read. Doesn't publish. */
    private boolean readBoard() {
        board.readLocalizerDataAndAllEncoderData(localizerData, encoderData);
        if (!localizerData.isDataValid() || !encoderData.isDataValid()) {
            unhealthyCounter++;
            SharedData.setUnhealthyCounter(unhealthyCounter);
            KLog.d("Octoquad_Update", () -> "invalid board data, encodersOk=" + encoderData.isDataValid() + " crcOk=" + localizerData.crcOk
                    + " status=" + localizerData.localizerStatus);
            return false;
        }
        OctoConfig.toRobotFrame(localizerData, boardPose);
        return true;
    }

    /** Publishes the last read to the three board raw slots, one shared seq, valid or not. */
    private void publishBoard(long tNanos) {
        long seq = ++rawSeq;
        RawSensors.PodCounts pods = RawSensors.PodCounts.from(encoderData, seq, tNanos);
        RawSensors.OctoImu imu = RawSensors.OctoImu.from(localizerData, seq, tNanos);
        RawSensors.OctoLocalizer loc = RawSensors.OctoLocalizer.from(localizerData, seq, tNanos);
        SharedData.setPodCounts(pods);
        SharedData.setOctoImu(imu);
        SharedData.setOctoLocalizer(loc);
    }

    /** Hub gyro into its raw slot when an IMUModule was handed over. A failed read publishes an invalid sample and never disturbs the
     *  board read or the pose. */
    private void publishHub() {
        IMUModule module = hubImu;
        if (module == null) {
            return;
        }
        long t = System.nanoTime();
        double yaw, rate;
        try {
            YawPitchRollAngles angles = module.getIMU().getRobotYawPitchRollAngles();
            // The SDK doesn't throw when the IMU chip returns no data: it hands back a fake 0 deg
            // with acquisition time 0 (seen 2026-12-21, chip dropped out mid-run and never came back).
            yaw = angles.getAcquisitionTime() == 0 ? Double.NaN : angles.getYaw(AngleUnit.RADIANS);
            rate = module.getIMU().getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate;
        } catch (RuntimeException e) {
            KLog.e("Octoquad_Update", "hub IMU read failed", e);
            yaw = rate = Double.NaN;
        }
        SharedData.setHubImu(RawSensors.HubImu.of(++hubSeq, t, yaw, rate));
    }

    /** The Control Hub gyro the odometry thread reads each tick; null = no hub read. Set on every
     *  startOdometry, before the thread starts, so it can't carry over from the last OpMode. */
    public void setHubImu(IMUModule hubImu) {
        this.hubImu = hubImu;
        method.restartHub(); // its yaw may have been reset since the last OpMode
        lastSource = method.source();
        lastHubValid = false;
    }

    /** Spec 008 comparison for this OpMode, or null. Set on every startOdometry (no carry-over). */
    public void setComparer(OdometryComparer comparer) {
        this.lastWritten = null; // a pose from the last OpMode is not a rezero
        this.comparer = comparer;
    }

    public OdometryComparer getComparer() {
        return comparer;
    }

    public OpModeUtilities getOpModeUtilities() {
        return opModeUtilities;
    }

    /** The raw SDK board, for calibration and raw reads. */
    public OctoQuad getBoard() {
        return board;
    }

    public HashMap<OdometrySensorCombinations, OdometrySnapshot> updateAll() {
        if (!opModeUtilities.getOpMode().opModeIsActive()) {
            return odometrySnapshotMap;
        }

        long sampleNanos = System.nanoTime();
        long currentTime = SystemClock.elapsedRealtime();
        double timeElapsedMS = currentTime - prevTime;
        boolean boardOk = readBoard();
        double readMs = (System.nanoTime() - sampleNanos) / 1e6;
        publishBoard(sampleNanos); // every read, valid or not
        publishHub(); // before the pose: the vote needs this tick's hub heading
        OdometryComparer cmp = comparer;
        if (!boardOk) {
            if (cmp != null) {
                cmp.update(SharedData.getPodCounts(), SharedData.getOctoImu(), SharedData.getHubImu(),
                        boardPose.x, boardPose.y, SharedData.getOdometryWheelIMUPosition(), Double.NaN, readMs);
            }
            return odometrySnapshotMap; // hold last pose, failure already counted
        }
        prevTime = currentTime;
        // Re-read each tick so resets written to SharedData (ResetOdometryToPos etc.) take effect.
        Position prev = SharedData.getOdometryWheelIMUPosition();
        if (cmp != null && lastWritten != null && !OdometryComparer.samePose(prev, lastWritten)) {
            cmp.matchPoseChanged(prev); // someone else rewrote the pose: logged, estimators untouched
        }

        boolean moved = method.update(SharedData.getPodCounts(), SharedData.getOctoImu(), SharedData.getHubImu());
        logVote();
        double dTheta = moved ? method.dTheta() : 0;
        double[] move = moved ? method.move(dTheta) : new double[2]; // robot frame: forward, right
        double sin = Math.sin(prev.getTheta()), cos = Math.cos(prev.getTheta());
        double fieldDx = move[0] * cos - move[1] * sin;
        double fieldDy = move[1] * cos + move[0] * sin;

        Position pos = prev.add(new Velocity(fieldDx, fieldDy, dTheta));

        if (timeElapsedMS > 0) {
            Velocity filtered = emaWheelIMU.calculateFilteredVelocity(
                    new Velocity(fieldDx / timeElapsedMS, fieldDy / timeElapsedMS, dTheta / timeElapsedMS));
            SharedData.setOdometryWheelIMUVelocity(filtered); // mm/ms, field frame
        }

        // Robot-relative delta, for OdometrySnapshot's relative velocity (same as DriveEncoderOdo).
        Velocity relDelta = new Velocity(move[0], move[1], dTheta);

        wheelIMUSnapshot.setCurrentPosition(pos);
        wheelIMUSnapshot.setCurrentVelocity(relDelta, timeElapsedMS);

        publishShotMotion(pos, sampleNanos);
        Position predicted = null;
        if (OdometryConfig.USE_PREDICTED_POSE) {
            PositionHistory.Motion m = SharedData.getShotMotion(); // the board's own velocity, just published
            predicted = PosePredictor.predict(pos, m.vx, m.vy, m.omega);
        }
        SharedData.setOdometryWheelIMUPosition(pos, sampleNanos, predicted);
        PosePredictor.log(pos, predicted, sampleNanos);
        lastWritten = pos;
        SharedData.setOdometryPositionMap(odometrySnapshotMap);
        SharedData.setUnhealthyCounter(unhealthyCounter);

        double intervalMs = lastTickNanos == 0 ? 0 : (sampleNanos - lastTickNanos) / 1e6;
        lastTickNanos = sampleNanos;
        lastTick = new Tick(++tickCount, pos, intervalMs, readMs);
        if (cmp != null) {
            cmp.update(SharedData.getPodCounts(), SharedData.getOctoImu(), SharedData.getHubImu(),
                    boardPose.x, boardPose.y, pos, intervalMs, readMs);
        }
        return odometrySnapshotMap;
    }

    /** This read's pose with the velocity the board measured, turned into the field frame, for aiming while driving. */
    private void publishShotMotion(Position pos, long sampleNanos) {
        // Copies: the next read overwrites encoderData
        int right = encoderData.velocities[OctoConfig.CH_X], back = encoderData.velocities[OctoConfig.CH_Y],
                left = encoderData.velocities[OctoConfig.CH_X2];
        double x = pos.getX(), y = pos.getY(), theta = pos.getTheta();
        SharedData.setShotMotion(() -> {
            double[] v = WheelAndHeadingVote.velocity(right, back, left);
            double sin = Math.sin(theta), cos = Math.cos(theta);
            return new PositionHistory.Motion(sampleNanos, x, y, theta,
                    v[0] * cos - v[1] * sin, v[1] * cos + v[0] * sin, v[2], 0, 0, 0);
        });
    }

    /** Every change of the heading source, and the hub IMU coming or going (it can die mid-run). */
    private void logVote() {
        char source = method.source();
        if (source != lastSource) {
            char from = lastSource;
            KLog.d(VOTE_TAG, () -> "event=source from=" + from + " to=" + source);
            lastSource = source;
        }
        boolean hubValid = SharedData.getHubImu().valid;
        if (hubValid != lastHubValid) {
            KLog.d(VOTE_TAG, () -> "event=hub valid=" + hubValid);
            lastHubValid = hubValid;
        }
    }

    /** Latest executor tick, or null before the first one. */
    public Tick getLastTick() {
        return lastTick;
    }

    public Position update() {
        return updateAll().get(OdometrySensorCombinations.WHEEL_IMU).getCurrentPosition();
    }
}
