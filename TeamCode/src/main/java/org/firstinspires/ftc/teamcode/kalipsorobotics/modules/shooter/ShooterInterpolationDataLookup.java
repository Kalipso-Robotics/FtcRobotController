package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig.MAX_HOOD;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig.MIN_HOOD;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterInterpolationConfig.*;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.FeedforwardFit;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import java.util.ArrayList;

/**
 * Linear interpolation lookup for shooter parameters based on manually tuned test data.
 * Rows live in ShooterInterpolationConfig.shooterData.
 */
public class ShooterInterpolationDataLookup implements IShooterPredictor {
    // No clamping - use the exact values from the manual tuning data

    public static class DataPoint {
        final double distanceMM;
        final double shooterRPS;
        final double hoodPosition;
        final double tofMS;

        DataPoint(double distanceMM, double rps, double hoodPosition, double tofMS) {
            this.distanceMM = distanceMM;
            this.shooterRPS = rps;
            this.hoodPosition = hoodPosition;
            this.tofMS = tofMS;
        }
    }

    // Rows come from ShooterInterpolationConfig.shooterData (distanceMM, rps, hoodPosition, tofMS).
    // Rebuilt by each constructor so a second lookup never duplicates rows.
    private final ArrayList<DataPoint> dataPoints = new ArrayList<>();
    private boolean emptyTableLogged = false;
    /** rps = [0] + [1] * m + [2] * m^2, m = distance in meters. Null with fewer than 3 different distances. */
    private final double[] rpsFit;

    /**
     * Default constructor - copies the rows from ShooterInterpolationConfig.shooterData.
     */
    public ShooterInterpolationDataLookup() {
        // 4 values per row; a trailing partial row is ignored.
        for (int i = 0; i + 3 < shooterData.length; i += 4) {
            dataPoints.add(new DataPoint(shooterData[i], shooterData[i + 1], shooterData[i + 2], shooterData[i + 3]));
        }
        rpsFit = fitRps();
    }

    /**
     * Get shooter parameters for a given distance using linear interpolation.
     * Empty table: safe default. Below the first row: first row. Above the last row: last row.
     *
     * @param distanceMM Distance to target in millimeters
     * @return Shooter parameters (RPS and hood position)
     */
    @Override
    public IShooterPredictor.ShooterParams predict(double distanceMM) {
        if (dataPoints.isEmpty()) {
            if (!emptyTableLogged) {
                emptyTableLogged = true;
                KLog.e(Shooter.TAG, "event=emptyInterpolationTable rps=" + DEFAULT_RPS + " hood=" + MIN_HOOD);
            }
            return toParams(DEFAULT_RPS, MIN_HOOD);
        }

        int i = segment(distanceMM);
        DataPoint lower = dataPoints.get(i);
        DataPoint upper = dataPoints.get(Math.min(i + 1, dataPoints.size() - 1));
        double t = fraction(distanceMM, lower, upper);
        return toParams(lerp(lower.shooterRPS, upper.shooterRPS, t), lerp(lower.hoodPosition, upper.hoodPosition, t));
    }

    /**
     * Ball time of flight in ms (launch to the Cell), interpolated like predict() but with no driver offsets.
     * Empty table: DEFAULT_TOF_MS.
     */
    public double timeOfFlightMS(double distanceMM) {
        if (dataPoints.isEmpty()) return DEFAULT_TOF_MS;
        int i = segment(distanceMM);
        DataPoint lower = dataPoints.get(i);
        DataPoint upper = dataPoints.get(Math.min(i + 1, dataPoints.size() - 1));
        return lerp(lower.tofMS, upper.tofMS, fraction(distanceMM, lower, upper));
    }

    /**
     * Slope of a quadratic fitted to the table's RPS (for kA). The straight lines predict() draws between rows would make
     * the slope jump at every row.
     */
    @Override
    public double rpsPerMM(double distanceMM) {
        if (rpsFit == null || distanceMM < dataPoints.get(0).distanceMM
                || distanceMM > dataPoints.get(dataPoints.size() - 1).distanceMM) {
            return 0;
        }
        return (rpsFit[1] + 2 * rpsFit[2] * distanceMM / 1000) / 1000;
    }

    /** Least squares over all rows. */
    private double[] fitRps() {
        double[][] a = new double[3][3];
        double[] b = new double[3];
        for (DataPoint p : dataPoints) {
            double m = p.distanceMM / 1000;
            double[] powers = {1, m, m * m};
            for (int r = 0; r < 3; r++) {
                for (int c = 0; c < 3; c++) a[r][c] += powers[r] * powers[c];
                b[r] += powers[r] * p.shooterRPS;
            }
        }
        return FeedforwardFit.solve3(a, b);
    }

    /** Index of the row at or below distanceMM (0 below the table, last row above it). Table must be non-empty. */
    private int segment(double distanceMM) {
        int i = 0;
        while (i < dataPoints.size() - 1 && distanceMM > dataPoints.get(i + 1).distanceMM) i++;
        return i;
    }

    /** Position of d between two rows, clamped to [0, 1] so the table ends hold their values. */
    private static double fraction(double d, DataPoint lower, DataPoint upper) {
        if (upper.distanceMM <= lower.distanceMM) return 0;
        return MathFunctions.clamp((d - lower.distanceMM) / (upper.distanceMM - lower.distanceMM), 0, 1);
    }

    private static double lerp(double a, double b, double t) {
        return a + t * (b - a);
    }

    private IShooterPredictor.ShooterParams toParams(double shooterRPS, double hood) {
        double clampedHood = clampHood(hood) + HOOD_INIT_OFFSET;
        return new IShooterPredictor.ShooterParams(shooterRPS + rpsOffset, clampedHood + hoodOffset);
    }

    /**
     * Clamp hood position to valid range.
     */
    private double clampHood(double hood) {
        return MathFunctions.clamp(hood, MIN_HOOD, MAX_HOOD); // MIN MAX HOOD SWITCHED WHILE FLIP DIRECTION BROKEN IN KSERVO
    }

    /**
     * Get the number of data points loaded.
     */
    public int getDataPointCount() {
        return dataPoints.size();
    }
}
