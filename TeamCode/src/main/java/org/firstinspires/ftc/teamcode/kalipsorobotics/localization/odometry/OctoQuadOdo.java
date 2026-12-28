package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.odometry;

import android.os.SystemClock;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.OdometrySensorCombinations;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometryComparer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.ExponentialVelocityFiltering;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometrySnapshot;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.HashMap;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OdometryConfig.alphaLinear;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.localization.configs.OdometryConfig.alphaTheta;

/**
 * Drop-in for {@link Odometry} that takes its motion from the OctoQuad's on-board localizer.
 * Same shape: singleton, {@code updateAll()}/{@code update()}, publishes to the WHEEL_IMU
 * SharedData slot, so every consumer (DriveAction, PurePursuit, turret, resets) is unchanged.
 * Switching an OpMode is {@code Odometry -> OctoQuadOdo}; {@code OpModeUtilities
 * .runOdometryExecutorService} has an overload for it.
 *
 * Like Odometry, each tick starts from the previous pose in SharedData and adds a delta, so
 * ResetOdometryToPos / ResetOdometryToLimelight and the auto start pose work without ever
 * writing to the board. The delta is the change in the board's own pose, rotated by the constant
 * offset between the board's heading and ours.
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

    // Board pose (robot convention) at the last valid read.
    private double prevBoardX, prevBoardY, prevBoardThetaRad;
    private long prevTime;
    private long unhealthyCounter = 0;

    // Raw slot writer (spec 005). seq counts every published board read, valid or not, and keeps
    // counting across an auto -> TeleOp reuse. The hub gyro has its own seq.
    private long rawSeq, hubSeq;
    private volatile IMUModule hubImu;
    // Spec 008: optional side-by-side comparison; null in match OpModes (no hub read, no math, no I/O).
    private volatile OdometryComparer comparer;
    /** The pose this class last wrote, to spot other writers (rezeroes) for the comparer. */
    private Position lastWritten;

    /** One valid executor tick, for timing diagnostics. Immutable. Board facts are not here: they
     *  live in the SharedData raw slots (getPodCounts / getOctoImu / getOctoLocalizer, spec 005). */
    public static final class Tick {
        public final long count;
        public final Position pose;
        /** Time since the previous valid tick started, and time spent in the combined board read
         *  only (the optional hub gyro read comes after and is not included). */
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

        if (!readBoard()) {
            throw new IllegalStateException("OctoQuad returned invalid localizer data right after calibration");
        }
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

    /** One combined read (localizer + all encoders) into prevBoard*; false (and a counted failure)
     *  if the localizer block is invalid. Encoder validity never affects the pose. Doesn't publish. */
    private boolean readBoard() {
        board.readLocalizerDataAndAllEncoderData(localizerData, encoderData);
        if (!localizerData.isDataValid()) {
            unhealthyCounter++;
            SharedData.setUnhealthyCounter(unhealthyCounter);
            KLog.d("Octoquad_Update", () -> "invalid localizer data, crcOk=" + localizerData.crcOk
                    + " status=" + localizerData.localizerStatus);
            return false;
        }
        OctoConfig.toRobotFrame(localizerData, boardPose);
        prevBoardX = boardPose.x;
        prevBoardY = boardPose.y;
        prevBoardThetaRad = Math.toRadians(boardPose.headingDeg);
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

    /** Hub gyro into its raw slot when an IMUModule was handed over (only OpModes that opt into the
     *  spec 008 comparison do). A failed read publishes an invalid sample and never disturbs the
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
        double lastBoardX = prevBoardX, lastBoardY = prevBoardY, lastBoardTheta = prevBoardThetaRad;
        boolean boardOk = readBoard();
        double readMs = (System.nanoTime() - sampleNanos) / 1e6;
        publishBoard(sampleNanos); // every read, valid or not
        OdometryComparer cmp = comparer;
        if (!boardOk) {
            publishHub();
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

        // Board field delta -> our field frame: constant rotation by (our heading - board heading).
        // Same rotation matrix as Odometry.rotate().
        double offset = prev.getTheta() - lastBoardTheta;
        double dx = prevBoardX - lastBoardX;
        double dy = prevBoardY - lastBoardY;
        double sin = Math.sin(offset), cos = Math.cos(offset);
        double fieldDx = dx * cos - dy * sin;
        double fieldDy = dy * cos + dx * sin;
        double dTheta = MathFunctions.angleWrapRad(prevBoardThetaRad - lastBoardTheta);

        Position pos = prev.add(new Velocity(fieldDx, fieldDy, dTheta));

        if (timeElapsedMS > 0) {
            Velocity filtered = emaWheelIMU.calculateFilteredVelocity(
                    new Velocity(fieldDx / timeElapsedMS, fieldDy / timeElapsedMS, dTheta / timeElapsedMS));
            SharedData.setOdometryWheelIMUVelocity(filtered); // mm/ms, field frame
        }

        // Robot-relative delta, for OdometrySnapshot's relative velocity (same as Odometry).
        double sinP = Math.sin(prev.getTheta()), cosP = Math.cos(prev.getTheta());
        Velocity relDelta = new Velocity(fieldDx * cosP + fieldDy * sinP,
                fieldDy * cosP - fieldDx * sinP, dTheta);

        wheelIMUSnapshot.setCurrentPosition(pos);
        wheelIMUSnapshot.setCurrentVelocity(relDelta, timeElapsedMS);

        SharedData.setOdometryWheelIMUPosition(pos, sampleNanos);
        lastWritten = pos;
        SharedData.setOdometryPositionMap(odometrySnapshotMap);
        SharedData.setUnhealthyCounter(unhealthyCounter);

        double intervalMs = lastTickNanos == 0 ? 0 : (sampleNanos - lastTickNanos) / 1e6;
        lastTickNanos = sampleNanos;
        lastTick = new Tick(++tickCount, pos, intervalMs, readMs);
        publishHub();
        if (cmp != null) {
            cmp.update(SharedData.getPodCounts(), SharedData.getOctoImu(), SharedData.getHubImu(),
                    boardPose.x, boardPose.y, pos, intervalMs, readMs);
        }
        return odometrySnapshotMap;
    }

    /** Latest executor tick, or null before the first one. */
    public Tick getLastTick() {
        return lastTick;
    }

    public Position update() {
        return updateAll().get(OdometrySensorCombinations.WHEEL_IMU).getCurrentPosition();
    }
}
