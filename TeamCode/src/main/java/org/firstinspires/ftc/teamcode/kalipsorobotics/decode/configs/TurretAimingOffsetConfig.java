package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;

import com.acmerobotics.dashboard.config.Config;

/**
 * Extra turret aim by how far the robot is off a Hive Cell's centerline. Read by TurretAimingOffsetLookup.
 *
 * Key: the robot's bearing off the Cell's outward centerline, degrees (TurretAutoAlign.hiveBearingDeg):
 * 0 = straight out, - = near (low-x) side, + = far side.
 * Value: extra bearing, degrees. The turret aims as if the robot stood at (bearing + value).
 * Same sign as the bearing = aim further the same way: row (45, 10) aims from 45 deg as if from 55 deg,
 * row (-45, -10) aims from -45 as if from -55. Sides are separate rows, so they can differ.
 * TurretAutoAlign turns this into the turret sign for each Cell's face; the same numbers work for Cell A and B.
 */
@Config
public class TurretAimingOffsetConfig {
    /** false = no bearing offset. */
    public static boolean ENABLED = true;

    // Rows of: bearingDeg, extraBearingDeg (sorted by bearing). Empty = no offset.
    // Below the first row: first row's value. Above the last row: last row's value.
    // Robot 2026-12-24, Cell A only, best guess from few shots.
    // bearingDeg, extraBearingDeg. Keep TURRET_OFFSET_DEG = 0 while testing.
    public static double[] bearingOffsetData = {
            -60, -4.5,   // sim only
            -50, -3.5,   // sim only
            -43, -2.0,   // your value: made 4 of 4 twice
            -34, -2.0,   // your value: made 3, 3, 4 of 4
            -28,  0.0,   // your value: made 3, 4, 4 of 4
            -5, -0.5,   // logged: made 4 of 4 five times
            0, -0.5,   // sim barely cares
            20,  0.0,   // sim barely cares
            40,  1.0,   // sim only, small effect
            56,  1.0,   // the big one: far corner
            60,  1.5,   // sim only
    };
    // Sim 2026-12-20. Comment = make rate without -> with the offset. "flag" = one distance's own best differs
    // (range shown) and it loses N pp with this averaged value. Tune in TeleOp (aimTrace: bearingDeg, bearingOffsetDeg).
//            -75, -4.5, // 0.15 -> 0.69; flag: a distance loses 20 pp vs its own best (-7.5..-3.5)
//            -70, -4.5, // 0.25 -> 0.73; flag: 14 pp (-6.75..-3.5)
//            -65, -3.5, // 0.34 -> 0.73; flag: 8 pp (-5.25..-3.5)
//            -60, -3.5, // 0.45 -> 0.72; flag: 3 pp (-4.5..-2.5)
//            -55, -2.5, // 0.52 -> 0.70
//            -50, -2.5, // 0.58 -> 0.70
//            -45, -2.0, // 0.61 -> 0.71
//            -40, -1.5, // 0.65 -> 0.71
//            -35, -1.5, // 0.66 -> 0.71
//            -30, -1.0, // 0.70 -> 0.73
//            -25, -1.0, // 0.74 -> 0.75
//            -20, -1.5, // 0.75 -> 0.75
//            -15, -1.0, // 0.75 -> 0.75
//            -10, -0.5, // 0.76 -> 0.76
//            -5, 0.0,   // 0.76 -> 0.76
//            0, 0.0,    // 0.76 -> 0.76
//            5, -0.5,   // 0.76 -> 0.76
//            10, 0.0,   // 0.76 -> 0.76
//            15, 0.0,   // 0.75 -> 0.75
//            20, 0.5,   // 0.75 -> 0.75
//            25, 0.5,   // 0.74 -> 0.75
//            30, 1.0,   // 0.71 -> 0.73
//            35, 1.0,   // 0.68 -> 0.72
//            40, 1.5,   // 0.67 -> 0.72
//            45, 1.5,   // 0.65 -> 0.73
//            50, 2.0,   // 0.58 -> 0.69
//            55, 2.5,   // 0.53 -> 0.69; flag: 3 pp (1.5..3.5)
//            60, 3.0,   // 0.43 -> 0.69; flag: 5 pp (2..4.5)
//            65, 3.5,   // 0.33 -> 0.68; flag: 10 pp (2.5..5.5)
//            70, 3.5,   // 0.23 -> 0.67; flag: 19 pp (2.75..6.5)
//            75, 4.0,   // 0.17 -> 0.64; flag: 21 pp (3..7.75)
    // far pos is +2 deg offset

}
