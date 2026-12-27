package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;


import static org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig.FEED_A_DELAY_MS;

import android.content.pm.FeatureGroupInfo;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.intake.IntakeConfig;

@Config
public class ShooterInterpolationConfig {
    public static final double FALLBACK_OUT_OF_RANGE_DISTANCE_MM = 3460;
    public static double rpsOffset = 0;
    public static double hoodOffset = 0;
    public static final double HOOD_INIT_OFFSET = 0;
    // Hood limits: ShooterConfig.MIN_HOOD / MAX_HOOD. Every hood value in shooterData must be inside them.
    public static double FAR_SHOOT_RPS = 66.5; // TODO-measure
    // One motor now spins 6 flywheels + 4 weights: the ceiling is about 1/kf (~87 RPS loaded), and the
    // PIDF needs headroom to recover between balls ando under NECTAR voltage sag. Shooter clamps every target to this.
    public static final double MAX_RPS = 70; // TODO-measure
    // Used when shooterData is empty so the shooter still spins to something sane.
    public static final double DEFAULT_RPS = 40; // TODO-measure
    // Time of flight used when shooterData is empty.
    public static final double DEFAULT_TOF_MS = 400;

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

    static double compensatedMaxHood = ShooterConfig.MAX_HOOD - maxHoodCompensate; //0.31754;
    public static final int BETWEEN_FAR_NEAR_TIP = 3240; // TODO-measure
    // Rows of: distanceMM, rps, hoodPosition, tofMS (sorted by distance). Empty until measured on the BIOBUZZ robot;
    // ShooterInterpolationDataLookup returns DEFAULT_RPS / MIN_HOOD while it is empty.
    // TODO-measure: fill the table; the commented-out rows above are DECODE carry-over, do not reuse them.

    static double adjustShooterRPS = 0.0;
    static double adjustHoodPos = 0.0;

    // Distance, ShooterRPS, HoodPos, TimeOfFlightMS (launch to Cell, read by SOTM). All 4 in every row: a missing one shifts
    // every row after it. The feed is not in the table: it runs at IntakeConfig.SHOT_FEED_POWER at every distance.
    // tof: Kalipsim LUT 2026-12-20 (launch to aim point, no feed latency: SOTMConfig.K absorbs it), interpolated
    // onto these rows. Video check 2026-12-19 agrees within ~30 ms except 851 mm (+76): 0.649/0.608/0.621/0.569/0.590 s
    // at 851/1040/1243/1436/1629 mm.
    public static double[] shooterData = {
            // hood rescaled 2026-12-26 from the old 0.14..0.264 hood range to MIN_HOOD..MAX_HOOD, not shot yet
            847, 49.3 + adjustShooterRPS, 0.3380 + adjustHoodPos, 400, // CLOSEST
            1116, 50.0 + adjustShooterRPS, 0.2973 + adjustHoodPos, 500,
            1305, 51.0 + adjustShooterRPS, 0.2832 + adjustHoodPos, 550,
            1465, 53.5 + adjustShooterRPS, 0.2721 + adjustHoodPos, 550, // TWO TIP STARTING SPOT (INNIT)
            1554, 53.4 + adjustShooterRPS, 0.2571 + adjustHoodPos, 600,
            1760, 55.6 + adjustShooterRPS, 0.2370 + adjustHoodPos, 700, // closer corner spot
            2293, 59.1 + adjustShooterRPS, 0.2353 + adjustHoodPos, 770,
    };
//    // NEW SHOOTER, NOT MEASURED: Kalipsim V2 simulation, a starting point only.
//    // Hood degrees: 0 = up (steepest), 19.5 = fully lowered. Columns match shooterData (tof in ms, no feed latency).
//    // To use: 1. run FlywheelTuner. 2. Measure the two hood servo positions. 3. Tune SIM_TO_REAL_RPS:
//    //   shoot from 936, 1462 and 2274 mm, k = RPS that scores / sim RPS at each, then use the average.
//    //   If k differs by more than about 2% between spots, one k is not enough: correct those rows by hand.
//    // adjustShooterRPS and adjustHoodPos are left out: they are old-robot corrections, k replaces them.
//    static double SIM_TO_REAL_RPS = 1.0; // TODO-measure, k: above 1 = the real shots land short
//    static double HOOD_SERVO_AT_0_DEG = 0; // TODO-measure
//    static double HOOD_SERVO_AT_19_5_DEG = 0; // TODO-measure
//    static double hoodServo(double deg) {
//        return HOOD_SERVO_AT_0_DEG + (HOOD_SERVO_AT_19_5_DEG - HOOD_SERVO_AT_0_DEG) * deg / 19.5;
//    }
//    public static double[] shooterData = {
//            936, 46.49 * SIM_TO_REAL_RPS, hoodServo(0), 495,
//            1085, 47.42 * SIM_TO_REAL_RPS, hoodServo(0), 570,
//            1194, 48.4 * SIM_TO_REAL_RPS, hoodServo(0.5), 609,
//            1316, 49.43 * SIM_TO_REAL_RPS, hoodServo(2.5), 615,
//            1462, 50.68 * SIM_TO_REAL_RPS, hoodServo(4.5), 627,
//            1591, 51.7 * SIM_TO_REAL_RPS, hoodServo(6.5), 628,
//            1761, 53.05 * SIM_TO_REAL_RPS, hoodServo(8.5), 641,
//            1930, 54.41 * SIM_TO_REAL_RPS, hoodServo(10), 662,
//            2100, 55.87 * SIM_TO_REAL_RPS, hoodServo(12), 674,
//            2274, 57.53 * SIM_TO_REAL_RPS, hoodServo(14), 684
//    };
//    // Kalipsim LUT 2026-12-06, RPS scale 1, aim back 2.6 up -1.5 (one table, Goal A and B)
//    public static double[] shooterData = {
//            762, 36.22 + adjustShooterRPS, 0.54,
//            914, 36.97 + adjustShooterRPS, 0.52,
//            1067, 37.74 + adjustShooterRPS, 0.5,
//            1219, 38.56 + adjustShooterRPS, 0.48,
//            1372, 39.44 + adjustShooterRPS, 0.46,
//            1524, 40.4 + adjustShooterRPS, 0.44,
//            1676, 41.35 + adjustShooterRPS, 0.43,
//            1829, 42.42 + adjustShooterRPS, 0.41,
//            1981, 43.61 + adjustShooterRPS, 0.39,
//            2134, 44.65 + adjustShooterRPS, 0.38,
//            2286, 45.71 + adjustShooterRPS, 0.37,
//            2438, 46.8 + adjustShooterRPS, 0.36
//    };
    
}
