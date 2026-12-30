package org.firstinspires.ftc.teamcode.kalipsorobotics.utilities;

import android.os.Process;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.beambreak.BallCountAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.AprilTagDetectionAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.odometry.DriveEncoderOdo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.odometry.OctoQuadOdo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometryComparer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.OdometryLogger;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OdometryConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.IMUModule;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.BallCountConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ThreadConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.TimeUnit;
import java.util.function.LongUnaryOperator;

public class OpModeUtilities {
    private final HardwareMap hardwareMap;
    private final LinearOpMode opMode;
    private final Telemetry telemetry;
    private List<LynxModule> allHubs;

    public OpModeUtilities(HardwareMap hardwareMap, LinearOpMode opMode, Telemetry telemetry) {
        KLog.d("OpModeUtilities", "Constructor called. OpMode: " + opMode.getClass().getName());
        this.hardwareMap = hardwareMap;
        this.opMode = opMode;
        this.telemetry = telemetry;
    }

    public HardwareMap getHardwareMap() {
        return hardwareMap;
    }

    public LinearOpMode getOpMode() {
        return opMode;
    }

    public Telemetry getTelemetry() {
        return telemetry;
    }

    public void setAllHubs(List<LynxModule> hubs) {
        this.allHubs = hubs;
    }

    public void clearBulkCache() {
        if (allHubs != null) {
            for (LynxModule hub : allHubs) {
                hub.clearBulkCache();
            }
        }
    }

    public static void shutdownExecutorService(ExecutorService executorService) throws InterruptedException {
        KLog.d("ExecutorService_Shutdown", "shutdownExecutorService called");
        // Phase 1: Request graceful shutdown
        executorService.shutdownNow();
        KLog.d("ExecutorService_Shutdown", "Requested shutdown, waiting for tasks to complete...");
        // Phase 2: Wait for tasks to finish gracefully
        boolean terminated = executorService.awaitTermination(1000, TimeUnit.MILLISECONDS);
        KLog.d("ExecutorService_Shutdown", "terminated status " + terminated);

    }

    /**
     * Starts odometry from the source OdometryConfig.USE_OCTOQUAD picks (OctoQuad pods or drive-port encoders) and runs it
     * on the executor. Both publish to SharedData.setOdometryWheelIMUPosition, so readers do not change.
     * start != null: a fresh instance at that pose (both singletons are cleared first).
     * start == null: reuse the instance the last OpMode left (auto -> TeleOp pose carry-over), or FieldConfig.CORNER_ZERO_POSE if none.
     * The OctoQuad calibrates its IMU the first time (up to 15 s, keep the robot still) and throws if "octoquad" is not in the config.
     * Raw sensor slots are reset first, every start, fresh or reuse (spec 005); the OctoQuad path then
     * refills them each tick after Start. The hub IMU is read only with OdometryConfig.USE_HUB_IMU or compare.
     * Pattern source: the DriveEncoderOdo.getInstance + runOdometryExecutorService pairs this replaces.
     */
    public static void startOdometry(OpModeUtilities opModeUtilities, ExecutorService executorService,
                                     DriveTrain driveTrain, IMUModule imuModule, Position start) {
        startOdometry(opModeUtilities, executorService, driveTrain, imuModule, start, false);
    }

    /**
     * Same as the 5-argument startOdometry, plus the spec 008 odometry comparison when compare is true:
     * an OdometryComparer starting at the resolved start pose (fresh, or the carried-over match pose),
     * RobotLogs/OdoCompare_*.csv and OdoCompare logcat lines. Match OpModes leave it off.
     * Both the comparer and the hub IMU are set on every call (null when off), so the opt-in can't carry
     * over from a test OpMode into the next TeleOp through the reused OctoQuadOdo.
     * T009 (2026-12-20): all existing callers use the 5-argument form (compare = false); only
     * test/octoquad/CompareOdometryTest passes true. TeleOp and the autos (decode/, biobuzz/) never do.
     * @return the comparer, or null when compare is false or odometry isn't on the OctoQuad.
     */
    public static OdometryComparer startOdometry(OpModeUtilities opModeUtilities, ExecutorService executorService,
                                                 DriveTrain driveTrain, IMUModule imuModule, Position start,
                                                 boolean compare) {
        SharedData.resetRawSensors(); // before any instance or thread: no stale raw data from the last OpMode
        if (start != null) {
            DriveEncoderOdo.setInstanceNull();
            OctoQuadOdo.setInstanceNull();
        }
        // null = keep the pose from auto if there is one; a fresh instance starts at the corner, not (0,0,0).
        Position fresh = (start == null) ? new Position(FieldConfig.CORNER_ZERO_POSITION) : start;
        boolean octo = OdometryConfig.USE_OCTOQUAD;
        OdometryComparer comparer = null;
        boolean readsHubImu = !octo;
        if (octo) {
            OctoQuadOdo octoQuadOdo = OctoQuadOdo.getInstance(opModeUtilities, fresh);
            if (compare) {
                if (imuModule == null) {
                    KLog.e("Robot_Odometry", "compare=true but no IMUModule: hub heading stays at the start");
                }
                // Read after getInstance: the fresh start, or the pose a reused instance carried over.
                comparer = new OdometryComparer(opModeUtilities, SharedData.getOdometryWheelIMUPosition());
            }
            octoQuadOdo.setComparer(comparer);
            readsHubImu = imuModule != null && (compare || OdometryConfig.USE_HUB_IMU);
            octoQuadOdo.setHubImu(readsHubImu ? imuModule : null);
            runOdometryExecutorService(executorService, octoQuadOdo);
        } else {
            if (compare) {
                KLog.e("Robot_Odometry", "compare=true needs OdometryConfig.USE_OCTOQUAD; running without it");
            }
            runOdometryExecutorService(executorService, DriveEncoderOdo.getInstance(opModeUtilities, driveTrain, imuModule, fresh));
        }
        boolean hubImu = readsHubImu;
        KLog.d("Robot_Odometry", () -> "event=start source=" + (octo ? "octo" : "wheel") + " start=" + start
                + " compare=" + compare + " hubImu=" + hubImu);
        return comparer;
    }

    /** Drive-port encoder odometry on its own thread. */
    public static void runOdometryExecutorService(ExecutorService executorService, DriveEncoderOdo odometry) {
        OpModeUtilities utilities = odometry.getOpModeUtilities();
        OdometryLogger odometryLogger = new OdometryLogger("OdometryDataCollector", utilities);
        runLoop(executorService, utilities.getOpMode(), false, "Odometry", ThreadConfig.ODOMETRY_PRIORITY, passMs -> ThreadConfig.ODOMETRY_NAP_MS,
                odometryLogger::close, () -> {
                    utilities.clearBulkCache();
                    odometry.updateAll();
                    odometryLogger.log(SharedData.getOdometryPositionMap());
                });
    }

    /**
     * Runs OctoQuad odometry in a separate thread, the same way as the DriveEncoderOdo overload. <p>
     * No clearBulkCache: the OctoQuad is read over its own I2C, not the hub's bulk cache.
     * No OdometryLogger: it needs a WHEEL history OctoQuadOdo doesn't have, so it skipped every
     * tick and only spammed KLog. Use OctoQuadOdo.getLastTick() for per-tick diagnostics.
     */
    public static void runOdometryExecutorService(ExecutorService executorService, OctoQuadOdo octoQuadOdo) {
        // Captured now, not read at the end: a slow-exiting thread must close only its own OpMode's file.
        OdometryComparer comparer = octoQuadOdo.getComparer();
        OpModeUtilities utilities = octoQuadOdo.getOpModeUtilities();
        runLoop(executorService, utilities.getOpMode(), false, "Odometry", ThreadConfig.ODOMETRY_PRIORITY, passMs -> ThreadConfig.ODOMETRY_NAP_MS,
                () -> {
                    if (comparer != null) comparer.close();
                }, octoQuadOdo::updateAll);
    }

    /**
     * Aim thread: solves the moving-shot aim while SOTM is on, then updates each of alsoRun, with SOTM on or
     * off (TeleOp: the turret and the shooter, so they never wait for the main loop's drive writes). The main loop must not
     * update those too: KOpMode.aimOnSotmThread.
     */
    public static void runSOTMExecutorService(ExecutorService executorService, SOTM sotm, Action... alsoRun) {
        OpModeUtilities utilities = sotm.getOpModeUtilities();
        List<Runnable> steps = new ArrayList<>();
        if (alsoRun.length > 0) steps.add(utilities::clearBulkCache); // fresh flywheel speed
        steps.add(sotm::update);
        for (Action action : alsoRun) steps.add(action::updateCheckDone);
        runLoop(executorService, utilities.getOpMode(), false, "Aim", ThreadConfig.AIM_PRIORITY, passMs -> ThreadConfig.AIM_NAP_MS,
                () -> { }, steps.toArray(new Runnable[0]));
    }

    /**
     * Runs the ball counter on its own thread, every BallCountConfig.READ_PERIOD_MS, during init too. Does nothing when
     * the beam breaks are not in the robot configuration.
     */
    public static void runBallCountExecutorService(ExecutorService executorService, BallCountAction ballCountAction) {
        if (!ballCountAction.isAvailable()) {
            return;
        }
        // If an update fails, the snapshot goes stale, which isFresh() shows.
        runLoop(executorService, ballCountAction.getOpModeUtilities().getOpMode(), true, "BallCount", ThreadConfig.BALL_COUNT_PRIORITY, passMs -> BallCountConfig.READ_PERIOD_MS - passMs,
                () -> { }, ballCountAction::updateCheckDone);
    }

    /** Vision thread: AprilTagDetectionAction (tags), then each of alsoRun (e.g. HiveStateDetectionAction, which reads those tags). */
    public static void runAprilTagExecutorService(ExecutorService executorService, AprilTagDetectionAction aprilTagDetectionAction,
                                                  Action... alsoRun) {
        if (aprilTagDetectionAction == null) {
            KLog.e("ExecutorService_Run", "aprilTagDetectionAction is null, not starting executor");
            return;
        }
        List<Runnable> steps = new ArrayList<>();
        steps.add(aprilTagDetectionAction::updateCheckDone);
        for (Action action : alsoRun) steps.add(action::updateCheckDone);
        // During init too (not just after START), so tags and the Hive state can be checked before the match.
        runLoop(executorService, aprilTagDetectionAction.getOpModeUtilities().getOpMode(), true, "AprilTag", ThreadConfig.APRIL_TAG_PRIORITY, passMs -> ThreadConfig.APRIL_TAG_NAP_MS,
                () -> { }, steps.toArray(new Runnable[0]));
    }

    /**
     * The one loop every thread runs, until Stop or shutdownExecutorService (see ThreadConfig for who runs when).
     * LoopMonitor logs its speed and errors.
     * @param runsInInit false = the first pass is after START
     * @param napMs from how long the pass took (ms) to how long to nap after it; at least 1 ms, so no loop can eat a core
     * @param onExit always runs once at the end
     * @param steps one pass, in order. One that throws does not stop the others: a SOTM error must not stop the flywheel
     */
    private static void runLoop(ExecutorService executorService, LinearOpMode opMode, boolean runsInInit, String name,
                                int priority, LongUnaryOperator napMs, Runnable onExit, Runnable... steps) {
        LoopMonitor monitor = new LoopMonitor(name);
        executorService.submit(() -> {
            try {
                KLog.d("ExecutorService_Run", () -> "event=started thread=" + name);
                Process.setThreadPriority(priority);
                while (!Thread.currentThread().isInterrupted() && !opMode.isStopRequested()) {
                    long startNanos = System.nanoTime();
                    if (runsInInit || opMode.isStarted()) {
                        for (Runnable step : steps) {
                            try {
                                step.run();
                            } catch (Exception e) {
                                monitor.failed(e);
                            }
                        }
                        monitor.passDone();
                    }
                    try {
                        Thread.sleep(Math.max(1, napMs.applyAsLong((System.nanoTime() - startNanos) / 1_000_000)));
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                    }
                }
            } catch (Throwable t) {
                monitor.died(t);
                throw t;
            } finally {
                monitor.stopped();
                onExit.run();
                KLog.d("ExecutorService_Run", () -> "event=exiting thread=" + name);
            }
        });
    }
}
