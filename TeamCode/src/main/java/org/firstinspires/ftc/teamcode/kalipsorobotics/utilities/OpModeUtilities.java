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
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.TimeUnit;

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
     * Runs the odometry in a separate thread <p>
     * Executor Service Parameter -> ExecutorService executorService = Executors.newSingleThreadExecutor(); <p>
     * Run shutdown after opMode ends
     * @param executorService
     * @param odometry
     */
    /**
     * Starts odometry from the source OdometryConfig.USE_OCTOQUAD picks (OctoQuad pods or drive-port encoders) and runs it
     * on the executor. Both publish to SharedData.setOdometryWheelIMUPosition, so readers do not change.
     * start != null: a fresh instance at that pose (both singletons are cleared first).
     * start == null: reuse the instance the last OpMode left (auto -> TeleOp pose carry-over), or FieldConfig.CORNER_ZERO_POSE if none.
     * The OctoQuad calibrates its IMU the first time (up to 15 s, keep the robot still) and throws if "octoquad" is not in the config.
     * Raw sensor slots are reset first, every start, fresh or reuse (spec 005); the OctoQuad path then
     * refills them each tick after Start. The hub IMU is read every tick, for the heading vote
     * (WheelAndHeadingVote); imuModule = null runs it without the hub.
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
            octoQuadOdo.setHubImu(imuModule);
            runOdometryExecutorService(executorService, octoQuadOdo);
        } else {
            if (compare) {
                KLog.e("Robot_Odometry", "compare=true needs OdometryConfig.USE_OCTOQUAD; running without it");
            }
            runOdometryExecutorService(executorService, DriveEncoderOdo.getInstance(opModeUtilities, driveTrain, imuModule, fresh));
        }
        KLog.d("Robot_Odometry", () -> "event=start source=" + (octo ? "octo" : "wheel") + " start=" + start
                + " compare=" + compare);
        return comparer;
    }

    public static void runOdometryExecutorService(ExecutorService executorService, DriveEncoderOdo odometry) {
        KLog.d("ExecutorService_Run", () -> "runOdometryExecutorService called");
        KLog.d("ExecutorService_Run", () -> "odometry instance: " + odometry);
        KLog.d("ExecutorService_Run", () -> "odometry.getOpModeUtilities(): " + odometry.getOpModeUtilities());

        OdometryLogger odometryLogger = new OdometryLogger("OdometryDataCollector", odometry.getOpModeUtilities());
        KLog.d("ExecutorService_Run", () -> "OdometryLogger created successfully");

        executorService.submit(() -> {
            try {
                KLog.d("ExecutorService_Run", () -> "Executor task started");
                Process.setThreadPriority(Process.THREAD_PRIORITY_FOREGROUND);
                KLog.d("ExecutorService_Run", () -> "About to check while condition - opModeUtilities=" + odometry.getOpModeUtilities());
                KLog.d("ExecutorService_Run", () -> "opModeUtilities.getOpMode()=" + odometry.getOpModeUtilities().getOpMode().opModeIsActive());
                KLog.d("ExecutorService_Run", () -> "opModeUtilities.getOpMode()=" + odometry.getOpModeUtilities().getOpMode().getClass().getSimpleName());
                while (!Thread.currentThread().isInterrupted()) {
                    try {
                        KLog.d("ExecutorService_Run", () -> "Odometry Thread is running. OpMode.isActive: " + odometry.getOpModeUtilities().getOpMode().opModeIsActive());
                        if (odometry.getOpModeUtilities().getOpMode().opModeIsActive()) {
                            KLog.d("ExecutorService_Run", () -> "Odometry OpModeIsActive. Running");
                            odometry.getOpModeUtilities().clearBulkCache();
                            odometry.updateAll();
                            odometryLogger.log(SharedData.getOdometryPositionMap());
                        }
                    } catch (Exception e) {
                        KLog.e("ExecutorService_Run", "Exception in odometry update loop", e);
                        // Continue running despite errors in individual updates
                    }
                }
                KLog.d("ExecutorService_Run", () -> "Odometry thread exiting - interrupted=" +
                    Thread.currentThread().isInterrupted() + ", opModeActive=" +
                    odometry.getOpModeUtilities().getOpMode().opModeIsActive());
            } finally {
                // CRITICAL: This always executes, even if thread is interrupted or exception occurs
                KLog.d("ExecutorService_Run", () -> "Finally. Closing odometry logger");
                odometryLogger.close();
                KLog.d("ExecutorService_Run", () -> "Odometry logger closed successfully");
            }
        });
    }

    /**
     * Runs OctoQuad odometry in a separate thread, the same way as the DriveEncoderOdo overload. <p>
     * No clearBulkCache: the OctoQuad is read over its own I2C, not the hub's bulk cache.
     * No OdometryLogger: it needs a WHEEL history OctoQuadOdo doesn't have, so it skipped every
     * tick and only spammed KLog. Use OctoQuadOdo.getLastTick() for per-tick diagnostics.
     */
    public static void runOdometryExecutorService(ExecutorService executorService, OctoQuadOdo octoQuadOdo) {
        KLog.d("ExecutorService_Run", () -> "runOdometryExecutorService(OctoQuadOdo) called");
        // Captured now, not read in finally: a slow-exiting thread must close only its own OpMode's file.
        OdometryComparer comparer = octoQuadOdo.getComparer();

        executorService.submit(() -> {
            try {
                Process.setThreadPriority(Process.THREAD_PRIORITY_FOREGROUND);
                while (!Thread.currentThread().isInterrupted()) {
                    try {
                        if (octoQuadOdo.getOpModeUtilities().getOpMode().opModeIsActive()) {
                            octoQuadOdo.updateAll();
                        }
                    } catch (Exception e) {
                        KLog.e("ExecutorService_Run", "Exception in octoquad update loop", e);
                        // Continue running despite errors in individual updates
                    }
                }
            } finally {
                if (comparer != null) comparer.close();
                KLog.d("ExecutorService_Run", () -> "Octoquad executor finished");
            }
        });
    }

    /**
     * SOTM thread: solves the moving-shot aim while SOTMConfig.K is not 0, then updates each of alsoRun, with SOTM on or
     * off (TeleOp: the turret, so it never waits for the main loop's drive writes). The main loop must not update those
     * too: KOpMode.aimOnSotmThread. Not the shooter: its hub writes took over half of every turret update (log
     * 2026-12-29), so it has its own thread, runShooterExecutorService. KLog Aim_Loop = time between two turret updates.
     */
    public static void runSOTMExecutorService(ExecutorService executorService, SOTM sotm, Action... alsoRun) {
        executorService.submit(() -> {
            KLog.d("ExecutorService_Run", () -> "SOTM executor task started / running");
            Process.setThreadPriority(Process.THREAD_PRIORITY_FOREGROUND);
            final int LOG_EVERY = 50;
            long lastNanos = 0, startNanos = 0, worstNanos = 0;
            int count = 0;
            while (!Thread.currentThread().isInterrupted()) {
                try {
                    if (sotm.getOpModeUtilities().getOpMode().opModeIsActive()) {
                        if (SOTM.isEnabled()) sotm.update();
                        for (Action action : alsoRun) action.updateCheckDone();

                        long now = System.nanoTime();
                        if (lastNanos == 0) {
                            startNanos = now;
                        } else {
                            worstNanos = Math.max(worstNanos, now - lastNanos);
                            if (++count == LOG_EVERY) {
                                double avgMs = (now - startNanos) / 1e6 / LOG_EVERY, worstMs = worstNanos / 1e6;
                                KLog.d("Aim_Loop", () -> String.format("avgMs=%.1f worstMs=%.1f", avgMs, worstMs));
                                startNanos = now;
                                worstNanos = 0;
                                count = 0;
                            }
                        }
                        lastNanos = now;
                    }
                    Thread.sleep(10); // leaves the hub link free for the other threads
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                } catch (Exception e) {
                    KLog.e("ExecutorService_Run", "Exception in SOTM update loop", e);
                    // Continue running despite errors in individual updates
                }
            }
            KLog.d("ExecutorService_Run", "SOTM thread exiting");
        });
    }

    /** Updates the shooter on its own thread, so neither the turret nor the main loop waits for its hub writes. The main loop must not update it too. */
    public static void runShooterExecutorService(ExecutorService executorService, OpModeUtilities opModeUtilities, Action shooterRun) {
        executorService.submit(() -> {
            Process.setThreadPriority(Process.THREAD_PRIORITY_FOREGROUND);
            while (!Thread.currentThread().isInterrupted()) {
                try {
                    if (opModeUtilities.getOpMode().opModeIsActive()) {
                        opModeUtilities.clearBulkCache(); // fresh flywheel speed
                        shooterRun.updateCheckDone();
                    }
                    Thread.sleep(10); // leaves the hub link free for the other threads
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                } catch (Exception e) {
                    KLog.e("ExecutorService_Run", "Exception in shooter update loop", e);
                    // Continue running despite errors in individual updates
                }
            }
            KLog.d("ExecutorService_Run", "Shooter thread exiting");
        });
    }

    /**
     * Runs the ball counter on its own thread, every BallCountConfig.READ_PERIOD_MS, during init too. Does nothing when
     * the beam breaks are not in the robot configuration. Ends with the OpMode, so it can't publish into the next one.
     */
    public static void runBallCountExecutorService(ExecutorService executorService, BallCountAction ballCountAction) {
        if (!ballCountAction.isAvailable()) {
            return;
        }
        executorService.submit(() -> {
            Process.setThreadPriority(Process.THREAD_PRIORITY_FOREGROUND);
            while (!Thread.currentThread().isInterrupted() && !ballCountAction.getOpModeUtilities().getOpMode().isStopRequested()) {
                long startNs = System.nanoTime();
                try {
                    ballCountAction.updateCheckDone();
                } catch (Exception e) {
                    KLog.e("ExecutorService_Run", "Exception in ball count update loop", e);
                    // Continue running: the snapshot goes stale, which isFresh() shows
                }
                long sleepMs = BallCountConfig.READ_PERIOD_MS - (System.nanoTime() - startNs) / 1_000_000;
                try {
                    Thread.sleep(Math.max(1, sleepMs));
                } catch (InterruptedException e) {
                    Thread.currentThread().interrupt();
                }
            }
            KLog.d("ExecutorService_Run", "Ball count thread exiting");
        });
    }

    /** Vision thread: AprilTagDetectionAction (tags), then each of alsoRun (e.g. HiveStateDetectionAction, which reads those tags). */
    public static void runAprilTagExecutorService(ExecutorService executorService, AprilTagDetectionAction aprilTagDetectionAction,
                                                  Action... alsoRun) {
        executorService.submit(() -> {
            try {
                KLog.d("ExecutorService", "Executor is running");
                if (aprilTagDetectionAction == null) {
                    KLog.e("ExecutorService_Run", "aprilTagDetectionAction is null, not starting executor");
                    return;
                }


                KLog.d("ExecutorService_Run", () -> "April tag executor task started / running");
                Process.setThreadPriority(Process.THREAD_PRIORITY_FOREGROUND);

                while (!Thread.currentThread().isInterrupted()) {
                    try {
                        // During init too (not just after START), so tags and the Hive state can be checked before the match.
                        if (!aprilTagDetectionAction.getOpModeUtilities().getOpMode().isStopRequested()) {
                            aprilTagDetectionAction.updateCheckDone();
                            for (Action action : alsoRun) action.updateCheckDone();
                        }
                        // ponytail: fixed nap instead of busy-spinning on the same frame (Limelight <= 90 fps ~ 11 ms);
                        // it used to burn a core the main loop needs. Wait on the frame timestamp if this ever lags.
                        Thread.sleep(10);
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                    } catch (Exception e) {
                        KLog.e("ExecutorService_Run", "Exception in AprilTag update loop", e);
                        // Continue running despite errors in individual updates
                    }
                }
                KLog.d("ExecutorService_Run", () -> "AprilTag thread exiting - interrupted=" +
                        Thread.currentThread().isInterrupted() + ", opModeActive=" +
                        aprilTagDetectionAction.getOpModeUtilities().getOpMode().opModeIsActive());
            } finally {
                // CRITICAL: This always executes, even if thread is interrupted or exception occurs
                KLog.d("ExecutorService_Run", () -> "Closing April Tag Executor Service");
            }
        });
    }
}