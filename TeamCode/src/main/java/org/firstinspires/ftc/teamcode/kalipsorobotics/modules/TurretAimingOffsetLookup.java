package org.firstinspires.ftc.teamcode.kalipsorobotics.modules;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretAimingOffsetConfig.ENABLED;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.TurretAimingOffsetConfig.bearingOffsetData;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;

/**
 * Linear interpolation over TurretAimingOffsetConfig.bearingOffsetData (bearingDeg, extraBearingDeg rows).
 * Reads the table on every call, not once like ShooterInterpolationDataLookup, so Dashboard edits apply live.
 */
public final class TurretAimingOffsetLookup {
    private TurretAimingOffsetLookup() {
    }

    /**
     * Extra bearing, degrees, for a robot bearingDeg off the Cell's centerline. 0 when disabled or the table is
     * empty. Outside the table: the nearest end row's value.
     */
    public static double extraBearingDeg(double bearingDeg) {
        double[] d = bearingOffsetData;
        int rows = d.length / 2; // a trailing partial row is ignored
        if (!ENABLED || rows == 0) return 0;
        int i = 0;
        while (i < rows - 1 && bearingDeg > d[2 * (i + 1)]) i++;
        int j = Math.min(i + 1, rows - 1);
        double x0 = d[2 * i], x1 = d[2 * j];
        double t = x1 <= x0 ? 0 : MathFunctions.clamp((bearingDeg - x0) / (x1 - x0), 0, 1);
        return d[2 * i + 1] + t * (d[2 * j + 1] - d[2 * i + 1]);
    }
}
