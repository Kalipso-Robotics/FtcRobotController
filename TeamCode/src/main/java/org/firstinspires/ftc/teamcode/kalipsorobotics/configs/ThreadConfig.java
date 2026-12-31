package org.firstinspires.ftc.teamcode.kalipsorobotics.configs;

import android.os.Process;

import com.acmerobotics.dashboard.config.Config;

/**
 * Who runs when. The Control Hub has 4 cores, so there are 4 lanes. OpModeUtilities starts the threads, KOpMode owns their
 * executor services.
 *
 * <pre>
 *   lane 1  odometry      OctoQuad read -> pose and speed            first: aim and field-centric drive use its pose
 *   lane 2  aim           SOTM -> turret -> flywheel and hood        TeleOp and AdaptiveBranchingSoloAuto; other autos aim in the main loop
 *   lane 3  main loop     gamepads, drive, intake, shot sequence
 *   lane 4  ball count    beam breaks                                last: these two share what is left
 *           AprilTags     Limelight tags -> Hive state
 * </pre>
 *
 * Android has no way to tie a Java thread to a core. A priority only decides who goes first when all 4 are busy.
 * It does not help with the hub: motor, servo and beam break commands go one at a time, whoever sends them. So:
 * - send the hub less before adding a thread (beams pause: BallCountConfig.PAUSE_AFTER_MS, hub IMU off: OdometryConfig.USE_HUB_IMU)
 * - one thread per motor or servo
 * - every loop naps, or a read that fails at once would eat a core
 *
 * Is one slow or dead? LoopMonitor: "Threads" on the driver station, and once a second KLog Odometry_Loop, Aim_Loop,
 * BallCount_Loop, AprilTag_Loop. Errors: KLog ExecutorService_Run.
 */
@Config
public class ThreadConfig {
    // ---- Priority (Android nice value: lower goes first) ----

    public static final int ODOMETRY_PRIORITY = Process.THREAD_PRIORITY_URGENT_DISPLAY; // -8
    public static final int AIM_PRIORITY = Process.THREAD_PRIORITY_FOREGROUND; // -2
    public static final int MAIN_LOOP_PRIORITY = Process.THREAD_PRIORITY_FOREGROUND; // -2
    public static final int BALL_COUNT_PRIORITY = Process.THREAD_PRIORITY_DEFAULT; // 0
    public static final int APRIL_TAG_PRIORITY = Process.THREAD_PRIORITY_DEFAULT; // 0

    // ---- Nap after each pass, ms (dashboard, live). The ball counter has a period instead: BallCountConfig.READ_PERIOD_MS ----

    /** Short: the OctoQuad read already waits. Only stops a spin when reads fail at once. */
    public static int ODOMETRY_NAP_MS = 1;
    /** Leaves the hub free for the main loop. */
    public static int AIM_NAP_MS = 10;
    /** The Limelight has a new frame every ~11 ms at best. */
    public static int APRIL_TAG_NAP_MS = 10;
}
