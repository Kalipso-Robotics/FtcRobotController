package org.firstinspires.ftc.teamcode.kalipsorobotics.configs;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;

/**
 * Shoot-on-the-move tunables. Units: mm, ms, rad.
 *
 * Tuning recipe: (1) measure time of flight per LUT row on slow-mo video (the 4th column of
 * ShooterInterpolationConfig.shooterData; miss ~= robot speed * flight-time error, so ~50 ms is plenty),
 * (2) check that shots standing still score, (3) run the "Shoot On The Move Test" OpMode and tune K on strafing shots.
 * Steps for the driver: docs/shoot-on-the-move.md.
 */
@Config
public class SOTMConfig {
    // ---- Switch ----

    /** false = SOTM off (dashboard, live), K keeps its value: normal aim, and LB waits for the turret and shooter. true = on,
     *  and LB fires right away. K = 0 is off too. */
    public static boolean ENABLED = false;

    // ---- Measured (physical constants, not Dashboard-tuned) ----

    /** Goal points in our alliance's own frame (no mirroring, see FieldConfig). Index 0 = Hive Cell A, 1 = Cell B (same points as SharedData.getTargetPoint()). */
    public static Point[] GOALS = {ShooterConfig.TARGET_POINT_1, ShooterConfig.TARGET_POINT_2};

    // Launcher position = TurretConfig.ROBOT_REL_TURRET_POINT (the ball leaves from the turret).

    // ---- Tuned: shot model ----

    /** Turret only (flywheel and hood: K_FLYWHEEL). Lead scale t' = K * t: the virtual goal leads by robot velocity * K * LUT time of flight. ~1
     *  (a bit above 1 covers feed/release latency). The ball keeps the robot's speed, so too little lead lands
     *  it AHEAD, the way the robot is driving: raise K. Lands behind (lagging the robot): lower K. */
    public static double K = 1.3;
    /** The same lead for the flywheel and hood: they look up the distance to a goal led by velocity * K_FLYWHEEL * time of
     *  flight. Tune it driving straight at and away from the goal, after K. Driving at the goal: shots long = raise it,
     *  short = lower it. 0 = they use the real distance. Does nothing while SOTM is off. */
    public static double K_FLYWHEEL = 1.3;

    // ---- Tuned: motion estimate ----

    /** Only without the OctoQuad, which measures velocity itself (OctoConfig.VELOCITY_INTERVAL_MS).
     *  Velocity is fitted over this much odometry history. Raise if the turret jitters while driving, lower if it is late
     *  when the robot speeds up or brakes. Leave it alone if neither happens. */
    public static double MOTION_FIT_WINDOW_MS = 200; // odometry samples are ~77 ms apart, up to ~220 (log 2026-12-29)

    // ---- Solver limits ----

    /** Passes of "distance -> flight time -> distance". It settles in 3 or 4, so raising it changes nothing; 0 = no lead at all. */
    public static int MAX_ITERATIONS = 6;
    /** An older solution is ignored and the aim falls back to no lead. Raise only if the test says NO SOLUTION while driving. */
    public static double MAX_SOLUTION_AGE_MS = 300; // longer than the slowest odometry gap plus one turret and shooter update

    // ---- Shot guard (SotmGuard): keeps GP1 LB shots from spraying while SOTM is on ----
    // One rule, before and during the shot: the turret is on its target and not about to hit an end of its travel.
    // Then LB fires right away. Mid-swing, LB fires when the swing ends; a swing during the feed shuts the stopper.

    /** true = no balls leave while the turret swings. false = LB always fires right away and nothing cuts the shot off. */
    public static boolean stopSpray = false;
    /** The turret is swinging when it is further than this from its target. Normal tracking stays well under it. */
    public static double GUARD_MAX_ERROR_DEG = 10; // TODO-measure
    /** Closer than this to an end of its travel (or there within the time a cut-off takes), the turret is about to swing round. */
    public static double GUARD_WRAP_MARGIN_DEG = 10; // TODO-measure
    /** Real turret speed under load. There is no encoder: how far the turret is behind is worked out from this. Lower = more careful. */
    public static double GUARD_TURRET_SPEED_DEG_S = 400; // TODO-measure: the servo's rated 400 deg/s would be 595 at the turret
    /** LB pressed mid-swing is forgotten after this long. A full swing takes about 0.9 s. */
    public static double GUARD_MAX_WAIT_MS = 1000; // TODO-measure

    // ---- "Shoot On The Move Test" OpMode only ----

    /** Drive power at full stick, 0 to 1. 1 = no cap; lower it for repeatable passes. RB still drives at 0.3. */
    public static double TEST_DRIVE_POWER = 1;
}
