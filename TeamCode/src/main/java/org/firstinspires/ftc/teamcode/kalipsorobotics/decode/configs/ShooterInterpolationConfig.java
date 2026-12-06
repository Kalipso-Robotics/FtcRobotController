package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;


import static org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig.FEED_RPS;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;

@Config
public class ShooterInterpolationConfig {
    public static final double FALLBACK_OUT_OF_RANGE_DISTANCE_MM = 3460;
    public static double rpsOffset = 0;
    public static double hoodOffset = 0;
    public static final double HOOD_INIT_OFFSET = 0;
    // LUT hood range. The mechanical hard limits are ShooterConfig.HOOD_DOWN_POS / HOOD_UP_POS.
    public final static double MIN_HOOD = 0; // TODO-measure //0.72 old hood
    public final static double MAX_HOOD = 1; // TODO-measure // 0.3 old hood 37.38mm space by caliper from bottom
    public static double FAR_SHOOT_RPS = 66.5; // TODO-measure
    // One motor now spins 6 flywheels + 4 weights: the ceiling is about 1/kf (~87 RPS loaded), and the
    // PIDF needs headroom to recover between balls ando under NECTAR voltage sag. Shooter clamps every target to this.
    public static final double MAX_RPS = 70; // TODO-measure
    // Used when shooterData is empty so the shooter still spins to something sane.
    public static final double DEFAULT_RPS = 40; // TODO-measure

    // Per-ball-type offsets. Unused until the robot can tell POLLEN from NECTAR.
    public static double POLLEN_RPS_OFFSET = 0;
    public static double POLLEN_HOOD_OFFSET = 0;
    public static double NECTAR_RPS_OFFSET = 0;
    public static double NECTAR_HOOD_OFFSET = 0;

    public static final double NEAR_SHOOT_RPS = 36.6; // TODO-measure
    public static final int FAR_DISTANCE = 2760; // TODO-measure
    public static final int NEAR_DISTANCE = 1785; // TODO-measure
    /** false = the hood goes exactly to the target position; true = it is nudged by the RPS error (hoodCompensateCoefficient). */
    public static boolean hoodCompensationEnabled = false;
    public static double maxHoodCompensate = 0.005; // TODO-measure //0.02166;
    public static double minHoodCompensate = -maxHoodCompensate;//-0.02166;

    public static double hoodCompensateCoefficient = maxHoodCompensate; // TODO-measure // 0.2

    public static  double DEFAULT_VOLTAGE = 12;

    static double compensatedMaxHood = MAX_HOOD - maxHoodCompensate; //0.31754;
    public static final int BETWEEN_FAR_NEAR_TIP = 3240; // TODO-measure
    // Rows of: distanceMM, rps, hoodPosition, intakeRPS (sorted by distance). Empty until measured on the BIOBUZZ robot;
    // ShooterInterpolationDataLookup returns DEFAULT_RPS / MIN_HOOD while it is empty.
    // TODO-measure: fill the table; the commented-out rows above are DECODE carry-over, do not reuse them.

    static double adjustShooterRPS = 0;

    //Distance, ShooterRPS, HoodPos, IntakeRPS
    public static double[] shooterData = {

            851, 36.0 + adjustShooterRPS, 0.5428, FEED_RPS,// VOLTAGE: 12.49
            1040, 37.6 + adjustShooterRPS, 0.5092, FEED_RPS,
            1243, 38.8 + adjustShooterRPS, 0.4856, FEED_RPS,
            1436, 39.9 + adjustShooterRPS, 0.4399, FEED_RPS,
            1629, 40.5 + adjustShooterRPS, 0.4189, FEED_RPS,
            //2188, 43.0 + adjustShooterRPS, 0.4192, FEED_RPS
    };
    // Kalipsim LUT 2026-12-04, RPS scale 1, aim back 2.6 up -1.5 (one table, Goal A and B)
//    public static double[] shooterData = {
//            762, 33.44 + adjustShooterRPS, 0.43, FEED_RPS,
//            914, 34.09 + adjustShooterRPS, 0.41, FEED_RPS,
//            1067, 34.61 + adjustShooterRPS, 0.38, FEED_RPS,
//            1219, 35.38 + adjustShooterRPS, 0.36, FEED_RPS,
//            1372, 36.21 + adjustShooterRPS, 0.34, FEED_RPS,
//            1524, 37.07 + adjustShooterRPS, 0.33, FEED_RPS,
//            1676, 37.98 + adjustShooterRPS, 0.31, FEED_RPS,
//            1829, 38.98 + adjustShooterRPS, 0.29, FEED_RPS,
//            1981, 39.9 + adjustShooterRPS, 0.28, FEED_RPS,
//            2134, 40.84 + adjustShooterRPS, 0.27, FEED_RPS,
//            2286, 42.03 + adjustShooterRPS, 0.25, FEED_RPS,
//            2438, 43.03 + adjustShooterRPS, 0.24, FEED_RPS
//    };
    
}
