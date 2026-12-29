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
            -43, -2.0,   // your value: made 4 of 4 twice
            -34, -2.0,   // your value: made 3, 3, 4 of 4
            -28,  0.0,   // your value: made 3, 4, 4 of 4
            -5, -0.5,   // logged: made 4 of 4 five times
            0,  0.0,   // straight out: no offset
            20,  0.0,   // sim barely cares
            40,  1.0,   // sim only, small effect
            56,  2.0,   // far corner, 2269 mm: made 16 of 16 on 2026-12-28
    };
}
