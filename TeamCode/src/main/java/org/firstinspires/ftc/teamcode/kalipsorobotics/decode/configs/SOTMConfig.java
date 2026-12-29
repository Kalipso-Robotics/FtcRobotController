package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;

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

    /** Dashboard kill switch: runs the SOTM thread and aims the turret at the virtual goal (and keeps it tracking
     *  during a shot). At standstill the lead is zero, so it aims like the static aim. */
    public static boolean aimTurret = false;
    /** Shooter RPS looks up the virtual-goal distance instead of the real one. Only applies while aimTurret is on.
     *  Turn on once the RPS LUT and PIDF are tuned. Off = shots while driving toward / away from the goal go long / short. */
    public static boolean adjustShooterRPS = false;

    // ---- Tuned: shot timing (SOTM shots only, TeleOp; Auto never has a fresh solution) ----

    /** Shooter counts as ready once RPS has been in tolerance this long (instead of ShooterConfig.timeToStabilize). */
    public static double SHOT_STABILIZE_MS = 40;
    /** From LB: if RPS is still not ready by now, the shot fires anyway. The turret is never waited for. */
    public static double SHOT_MAX_WAIT_MS = 250;
    /** ...but never while RPS is further off than this (flywheel still spinning up). */
    public static double SHOT_FORCE_MAX_RPS_ERROR = 3; // TODO-measure

    // ---- Measured (physical constants, not Dashboard-tuned) ----

    /** Goal points in our alliance's own frame (no mirroring, see FieldConfig). Index 0 = Hive Cell A, 1 = Cell B (same points as SharedData.getTargetPoint()). */
    public static Point[] GOALS = {ShooterConfig.TARGET_POINT_1, ShooterConfig.TARGET_POINT_2};

    // Launcher position = TurretConfig.ROBOT_REL_TURRET_POINT (the ball leaves from the turret).

    // ---- Tuned: shot model ----

    /** Lead scale t' = K * t: the virtual goal leads by robot velocity * K * LUT time of flight. ~1
     *  (a bit above 1 covers feed/release latency). The ball keeps the robot's speed, so too little lead lands
     *  it AHEAD, the way the robot is driving: raise K. Lands behind (lagging the robot): lower K. */
    public static double K = 1.0;

    // ---- Tuned: motion estimate ----

    /** Velocity is fitted over this much odometry history. Raise if the turret jitters while driving, lower if it is late
     *  when the robot speeds up or brakes. Leave it alone if neither happens. */
    public static double MOTION_FIT_WINDOW_MS = 60;

    // ---- Solver limits ----

    /** Passes of "distance -> flight time -> distance". It settles in 3 or 4, so raising it changes nothing; 0 = no lead at all. */
    public static int MAX_ITERATIONS = 6;
    /** An older solution is ignored and the aim falls back to no lead. Raise only if the test says NO SOLUTION while driving. */
    public static double MAX_SOLUTION_AGE_MS = 100; // the turret and shooter writes run between two solutions

    // ---- "Shoot On The Move Test" OpMode only ----

    /** Drive power at full stick, 0 to 1. 1 = no cap; lower it for repeatable passes. RB still drives at 0.3. */
    public static double TEST_DRIVE_POWER = 1;
}
