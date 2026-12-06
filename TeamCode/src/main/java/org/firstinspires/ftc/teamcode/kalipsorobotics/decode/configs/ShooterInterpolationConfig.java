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
    public final static double MAX_HOOD = 0.5; // TODO-measure // 0.3 old hood 37.38mm space by caliper from bottom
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
            // 2026-11-28 ShotLog, kf 0.0158: 38 RPS at 992-996 mm, hood 0.301 made 4,3,3,3,0 of 4 (0.296-0.300 all 0).
            // Replaces 950 (34.5 / 0.425) and 1100 (37 / 0.420): their hood was too low in the close zone and made a
            // 0.420 -> 0.305 jump before 1250. Closer than 993 mm uses this row.
            // 2026-11-28 01:27 LUT-mode session (vs the 0.301/0.297/0.286/0.282 it ran): most misses went OVER the goal
            // -> 1218-1394 lowered ~0.002; only 1056 mm @ 0.2999 hit the HIVE bottom -> 993 nudged up (1081 @ 0.2994 made 4,
            // so kept small). 1540+ untouched so far-corner shots stay as before.
            // 2026-11-28 01:39 session: 45/80, most misses "a little high" -> 993 -0.001, 1218-1702 -0.0015.
            // 2251 untouched (far corner, not shot this session).
            998,  37.6 + adjustShooterRPS, 0.3428, FEED_RPS,
            // 2026-11-28 01:05 ShotLog (~10.3 V loaded; shots under 9.5 V ignored). Old 1250 (0.305) / 1400 (0.295)
            // rows read ~0.008-0.013 high. 1218: 0.2955-0.2975 made 3,2,3,2,2. 1340: 0.2855-0.2866 made 20/24.
            // 1394 (target B): 0.2819 made 4,2,4; 0.2814+ above missed.
            // 2026-11-29 11:20 session (~10.9 V, made out of 4; BallsLoaded read 0 all session). Best trims were all
            // ~-0.003 hood: 1205 @ 38.73-38.83 / 0.2905-0.2915 made 4,4,3,3,3; 1264 @ 0.2858 made 4,3 (0.2884-0.2894
            // ~2.5 avg); 1280 @ 0.2865 made 3,3,3; 1523 @ 39.2-39.3 / 0.2849-0.2859 made 4,3,3,3,3 (was 1540 / 0.2885).
            // 1826 not used: aim trim was capped at 254 mm there, so the misses are aim, not RPS / hood.
            1101, 37.1 + adjustShooterRPS, 0.3178, FEED_RPS,
            1204, 36.6 + adjustShooterRPS, 0.3278, FEED_RPS,
            1277, 38.1 + adjustShooterRPS, 0.2829, FEED_RPS,
            // 2026-11-29 11:50 session (high/short marked). 1328: 39.45 @ 0.280-0.285 mostly SHORT (14 of 22 shots);
            // 38.65-38.95 @ 0.2906-0.2917 balanced (H 4 / S 4 of 25, avg 2.8 made). Was 1340 / 39.3 / 0.2825.
            1326, 38.1 + adjustShooterRPS, 0.2829, FEED_RPS,
            1390, 38.6 + adjustShooterRPS, 0.28, FEED_RPS,
            1527, 40.1 + adjustShooterRPS, 0.265, FEED_RPS,
            // 1659-1760 at 40.3-40.5 @ 0.2757-0.2802: every marked miss HIGH (14 H, 0 S). Replaces 1702 / 40.5 / 0.2785.
            1705, 41.1 + adjustShooterRPS, 0.2579, FEED_RPS,
            1802, 40.1 + adjustShooterRPS, 0.2530, FEED_RPS,
            1911, 40.1 + adjustShooterRPS, 0.2530, FEED_RPS,
//            1862, 39 + adjustShooterRPS, 0.285, FEED_RPS
            2251, 40.6 + adjustShooterRPS, 0.285, FEED_RPS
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
