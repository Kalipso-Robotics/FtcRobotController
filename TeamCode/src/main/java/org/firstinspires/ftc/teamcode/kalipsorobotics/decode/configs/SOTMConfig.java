package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;

import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Point;

/**
 * Shoot-on-the-move tunables. Units: mm, ms, rad.
 *
 * Tuning recipe: (1) measure time of flight per LUT row on slow-mo video (the 5th column of
 * ShooterInterpolationConfig.shooterData; miss ~= robot speed * flight-time error, so ~50 ms is plenty),
 * (2) measure TurretConfig.ROBOT_REL_TURRET_POINT, (3) on strafing shots tune K until they land.
 */
@Config
public class SOTMConfig {
    // ---- Switch ----

    /** Dashboard kill switch: runs the SOTM thread and aims the turret at the virtual goal (and keeps it tracking
     *  during a shot). At standstill the deadband makes the solution equal the static aim. */
    public static boolean aimTurret = false;
    /** Shooter RPS looks up the virtual-goal distance instead of the real one. Only applies while aimTurret is on.
     *  Turn on once the RPS LUT and PIDF are tuned. */
    public static boolean adjustShooterRPS = false;

    // ---- Tuned: shot timing (SOTM shots only, TeleOp; Auto never has a fresh solution) ----

    /** Shooter counts as ready once RPS has been in tolerance this long (instead of ShooterConfig.timeToStabilize). */
    public static double SHOT_STABILIZE_MS = 40;
    /** From LB: any gate still not ready by now is forced done and the shot fires. 0 = fire immediately. */
    public static double SHOT_MAX_WAIT_MS = 250;

    // ---- Measured (physical constants, not Dashboard-tuned) ----

    /** Goal points in our alliance's own frame (no mirroring, see FieldConfig). Index 0 = Hive Cell A, 1 = Cell B (same points as SharedData.getTargetPoint()). */
    public static Point[] GOALS = {ShooterConfig.TARGET_POINT_1, ShooterConfig.TARGET_POINT_2};

    // Launcher position = TurretConfig.ROBOT_REL_TURRET_POINT (the ball leaves from the turret).

    // ---- Tuned: shot model ----

    /** Lead scale t' = K * t: the virtual goal leads by robot velocity * K * LUT time of flight. ~1
     *  (a bit above 1 covers feed/release latency). Raise it if moving shots land behind the direction
     *  of travel, lower it if they land ahead. */
    public static double K = 1.0;

    // ---- Tuned: motion estimate ----

    /** Velocity is fitted over this much odometry history. */
    public static double MOTION_FIT_WINDOW_MS = 60;

    // ---- Solver limits ----

    public static int MAX_ITERATIONS = 6;
    public static double MAX_SOLUTION_AGE_MS = 50;
}
