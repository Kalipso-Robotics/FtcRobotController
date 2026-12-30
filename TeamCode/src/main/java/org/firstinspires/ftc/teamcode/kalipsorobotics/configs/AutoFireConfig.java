package org.firstinspires.ftc.teamcode.kalipsorobotics.configs;

import com.acmerobotics.dashboard.config.Config;

/**
 * TeleOp auto fire tunables (AutoFireGate has the logic). Units: mm, ms, deg.
 *
 * The STOP limits are looser than the START ones on purpose, so a shot does not flicker on and off at a limit. Keep it so.
 * Flywheel error and turret aim use the same limits as a driver's shot: ShooterRun.*_TOLERANCE (held for
 * ShooterConfig.timeToStabilize) and TurretConfig.TELEOP_TOLERANCE_DEG.
 */
@Config
public class AutoFireConfig {
    // ---- Switch ----

    /** Auto fire is on when TeleOp starts. GP1 Y toggles it. */
    public static boolean ENABLED_DEFAULT = false;

    // ---- Zone ----

    /**
     * Closest shot, turret pivot to aim point: the same distance as "Distance" on the driver's screen. The zone ends at the
     * straight line, parallel to the wall, that touches this circle, so it also sets how deep the zone is (about 650 mm).
     */
    public static double MIN_DISTANCE_MM = 850;
    /** A shot starts only this far inside the zone; it is cut off at the zone's real edge. */
    public static double START_INSET_MM = 50; // TODO-measure

    // ---- Start limits ----

    public static double START_MAX_SPEED_MM_S = 100; // TODO-measure
    public static double START_MAX_SPIN_DEG_S = 10; // TODO-measure
    /** The turret must be this far from both ends of its travel: past an end it swings all the way round. */
    public static double WRAP_MARGIN_DEG = 15; // TODO-measure
    /** Everything must be good for this long without a break. */
    public static double START_HOLD_MS = 100; // TODO-measure

    // ---- Cut-off limits while the balls feed (the turret is locked, so robot movement is aim error) ----

    public static double STOP_MAX_SPEED_MM_S = 250; // TODO-measure
    public static double STOP_MAX_SPIN_DEG_S = 25; // TODO-measure
    public static double STOP_MAX_AIM_ERROR_DEG = 4; // TODO-measure
    /** After a cancelled shot the turret stays still this long, so it does not swing while the stopper is still closing. */
    public static double CANCEL_TURRET_HOLD_MS = 300; // TODO-measure

    // ---- Safety ----

    /** Odometry older than this blocks auto fire and cuts off a running auto shot. */
    public static double MAX_ODOMETRY_AGE_MS = 200;
}
