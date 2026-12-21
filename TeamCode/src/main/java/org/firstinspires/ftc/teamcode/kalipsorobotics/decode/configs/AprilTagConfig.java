package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;


import com.acmerobotics.dashboard.config.Config;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.AllianceColor;

@Config
public class AprilTagConfig {


    // DECODE goal point. Only Shooter.TARGET_POINT (used by the old decode/auto OpModes) still reads these two.
    public static double APRILTAG_X_REL_FIELD_MM = 3076.6; // 3115 FROM TUNE | 3,076.6 FROM MEASURE FIELD WITH TAPE MEASURE
    public static double APRILTAG_Y_REL_FIELD_MM = 1013.5; //951.43 Tuned until zero | 1,013.5 mm IS FROM MEASURED FIELD WITH TAPE MEASURE

    // ---- Limelight mount (measured, not Dashboard-tuned) ----

    // From CAD 2026-11-23: Limelight STEP model on Albert Shooter (Linkage hood), glass center vs lazy susan center.
    // The camera faces the same way as the shooter. Floor = bottom of the mecanum wheels in BioBuzz Robot Assembly V1.
    /** Camera on the turret, turret frame (x forward, y right, theta = camera yaw vs the turret).
     *  x: measured 2026-12-19, lens 113.862 mm ahead of robot centre at turret 0, minus ROBOT_REL_TURRET_POINT 5.6 (CAD was 101.9).
     *  y: still CAD. */
    public static final Position TURRET_REL_CAM_POS = new Position(113.862 - 5.6, -0.5, 0);
    /** Lens height above the tiles. Measured on the robot 2026-12-19 (CAD said ~388). */
    public static final double CAM_HEIGHT_MM = 384.12;
    /** Camera tilt above horizontal (the tags are overhead). From CAD: optical axis (0, 0.819, 0.574). */
    public static final double CAM_PITCH_DEG = 35.0;

    // ---- BIOBUZZ tags (manual 9.6, 9.9, Figures 9-9, 9-10, 9-15, 9-17) ----
    // 36h11, 3.25 in, four per CELL on the CELL's underside. Set the Limelight pipeline to 36h11, size 82.55 mm.
    // A HIVE tips +-30 deg about its pivot, so each tag has one 3D spot while its CELL is up and another while it is
    // down. The measured tag height tells the two apart (they are ~360 mm apart), which gives both the robot position
    // and the goal state (which CELL can be scored in).
    // Cell A is the high-y CELL of an alliance's own frame, B the low-y one (see FieldConfig).
    // Red: audience side 34-37 (A), far side 30-33 (B). Blue: far side 42-45 (A), audience side 38-41 (B).

    public static int[] cellATagIds(AllianceColor allianceColor) {
        return allianceColor == AllianceColor.RED ? new int[]{34, 35, 36, 37} : new int[]{42, 43, 44, 45};
    }

    public static int[] cellBTagIds(AllianceColor allianceColor) {
        return allianceColor == AllianceColor.RED ? new int[]{30, 31, 32, 33} : new int[]{38, 39, 40, 41};
    }

    private static final double IN = 25.4;
    private static final double FIELD_MM = FieldConfig.FIELD_MM;
    /** Pivot axis height above the tiles. Official BIOBUZZ CAD, 2026-11-26. */
    public static final double HIVE_PIVOT_Z_MM = 1116.3;
    public static final double HIVE_TILT_RAD = Math.toRadians(30);
    /** Each HIVE's pivot is this far from the field center along x (25.5 in center to center). */
    public static final double HIVE_X_FROM_CENTER_MM = 323.6; // CAD 2026-11-26 (manual 25.5 in / 2 = 323.85)
    /** Tag centerline from the pivot along the level arm. Official BIOBUZZ CAD + manual tag drawing, 2026-11-26
     *  (the 2026-11-23 value 356.1 was the sheet center; the tags sit 6.3 mm toward the Cell front). */
    public static final double TAG_ALONG_ARM_MM = 362.4;
    /** CELL underside (printed tag face) below the pivot axis, level. Official BIOBUZZ CAD, 2026-11-26. */
    public static final double TAG_BELOW_PIVOT_MM = 38.1;
    /** Tag centers across the cluster, in printed order (lowest ID first), cluster center = CELL centerline. */
    private static final double[] TAG_ACROSS_MM = {-6.5 * IN, -2.75 * IN, 2.75 * IN, 6.5 * IN};

    // ---- Gates ----

    /** A tag whose measured height is further than this from both its up and down heights is ignored (HIVE tipping, bad solve). */
    public static double TAG_HEIGHT_TOLERANCE_MM = 120;
    /** All tags in one frame must put the robot within this of their average, or the frame gives no position. */
    public static double MAX_TAG_SPREAD_MM = 150;
    /** Only this many tags per frame (the closest ones with a pose) feed the rezero pose; far tags flip more often. */
    // [2026-12-20] 2: at 1.6-2.2 m ~42% of per-tag poses were flipped, mostly the far ones (Match-0-LimelightTagPoseTest 18:06)
    public static int REZERO_CLOSEST_TAGS = 2;
    /** A tag whose solve puts the camera further than this from CAM_HEIGHT_MM / CAM_PITCH_DEG is a flipped solve: its pose is dropped. */
    // [2026-12-20] good tags read camZ 366-399 / pitch 34.9-36; flipped ones -62..266 / 38-50 (Match-0-LimelightTagPoseTest 18:06)
    public static double FLIP_CAM_Z_MM = 40;
    public static double FLIP_CAM_PITCH_DEG = 3;
    /** A tag pose on the other side of a field half line from odometry is dropped, unless odometry is within this of that line. */
    public static double QUADRANT_MARGIN_MM = 300;
    /** Tags must span at least this (field mm) for a heading. Neighbouring tags in a cluster are ~95 mm apart. */
    public static double HEADING_MIN_BASELINE_MM = 90;
    /** Rezero also sets heading from the tags (2+ tags in view). false = x/y only, heading stays from the IMU. */
    // [2026-12-19] off: Dec 11 Vision_OdoReset swung heading ±15-20° with alternating signs (docs/odometry-drift-investigation-2026-12-19.md)
    public static boolean REZERO_HEADING = false;
    /** A tag heading further than this from the IMU is not applied (x/y still is): likely a bad turret angle. */
    public static double MAX_HEADING_FIX_DEG = 5; // TODO-measure: drift is ~2.5 deg and the spread gate cannot see a bias every sample shares (research R7)
    /** A Limelight fix older than this is not used to re-zero odometry. */
    public static double MAX_FIX_AGE_MS = 150;

    // ---- Limelight rezero from the bundled field maps (spec 007) ----

    /**
     * Limelight target-space axes -> field-map tag axes. Rows = the tag's X (out of the face), Y, Z written in target axes
     * (x right, y down, z into the tag): tag X = -z_t, tag Y = +x_t, tag Z = -y_t. A proper rotation (det +1).
     * UNVERIFIED on the Hive tags until the first robot run: the camera height readout (~384 mm) says if it is wrong.
     */
    public static final double[][] AXES_TARGET_TO_TAG = {{0, 0, -1}, {1, 0, 0}, {0, -1, 0}};
    /** Only the last this-many ms of samples count towards the vision pose. */
    public static double REZERO_WINDOW_MS = 1000;
    /** Fewest samples in the window for a rezero. */
    public static int REZERO_MIN_SAMPLES = 6;
    /** Samples further than this from the median pose (mm / deg) mean the tags disagree: no rezero. */
    public static double REZERO_MAX_SPREAD_MM = 50;
    public static double REZERO_MAX_SPREAD_DEG = 3;
    /** "Robot still" for a rezero: below this speed (mm/s) and turn rate (deg/s). */
    public static double REZERO_MAX_SPEED_MM_S = 20;
    public static double REZERO_MAX_TURN_DEG_S = 5;
    /** ShootAllAction's rezero also writes heading. Stays off until the robot run passes. */
    public static boolean REZERO_HEADING_AFTER_SHOT = false;

    // ---- Sliding window over camera frames (AprilTagDetectionAction) ----

    /** How many of the latest camera frames (with our tags in them) are remembered. */
    public static final int HIVE_WINDOW_FRAMES = 5;
    /** Frames older than this no longer count (the robot looked away, or the camera was off). */
    public static double HIVE_WINDOW_MAX_AGE_MS = 300;
    /** A Limelight result older than this when we read it is thrown away (stale cached frame). */
    public static double MAX_LIMELIGHT_STALENESS_MS = 100;
    /** An auto only believes the HIVE's up CELL if it was seen this recently. */
    public static double HIVE_STATE_MAX_AGE_MS = 2000; // TODO-measure: how stale a sighting may be before the Hive may have tipped since
    /**
     * TeleOp LB passes instead of shooting only once the camera has said "the other Cell is up" without a break for this
     * long (SharedData.isCellConfirmedDown). A short false streak of frames can't turn a shot into a pass.
     */
    public static double HIVE_DOWN_CONFIRM_MS = 500; // TODO-measure: longer = safer, but passes start later after a real tip
    /** A CELL is published as up once this many frames in the window say so and none say the other CELL. */
    public static int HIVE_WINDOW_MIN_AGREE = 3;
    /** Tipping is published once this many frames in the window say tipping. */
    public static int HIVE_WINDOW_MIN_TIPPING = 2;
    /**
     * During a look (SharedData.startHiveLook), frames with none of our tags for this long, with the turret still and
     * the Hive not tipping, mean the looked-at Cell is down: a down Cell's tags turn almost edge-on to the camera.
     */
    public static double HIVE_NO_TAGS_MS = 1000; // TODO-measure
    /**
     * "No tags = down" only counts with the robot this close to the looked-at Cell (ShooterConfig TARGET_POINT_1/2).
     * Further out the Limelight misses the tags even when the Cell is up. 2026-12-06 TwoTipSoloAuto logs, Cell A up:
     * no tags at 1.42 m and 1.62 m (the garden), seen at 1.30 m and 1.22 m. TODO-measure the real limit.
     */
    public static double HIVE_NO_TAGS_MAX_DIST_MM = 1350;
    /** Longest a WaitForHiveAction waits before the auto goes on with vision's best answer. */
    public static double HIVE_WAIT_TIMEOUT_MS = 5000; // TODO-measure
    /** A robot position is published once this many frames in the window have one (their average is published). */
    public static int HIVE_WINDOW_MIN_FIXES = 2;

    /**
     * Tag center in an alliance's own frame, {x, y, z} mm, or null if the ID is not a HIVE tag.
     * Built in the RED frame (manual top view, origin top-left, +x right, +y down = Figure 9-17 as printed);
     * BLUE is the same field rotated 180 deg. VERIFY against the real field.
     */
    public static double[] tagFieldXYZ(int id, boolean cellUp, AllianceColor allianceColor) {
        if (id < 30 || id > 45) return null;
        int cluster = (id - 30) / 4; // 0 red far, 1 red audience, 2 blue audience, 3 blue far
        int index = (id - 30) % 4;
        boolean red = cluster < 2;
        boolean far = cluster == 0 || cluster == 3;

        // Figure 9-17 (top view): far clusters read high ID -> low ID left to right, audience clusters low -> high.
        double across = far ? -TAG_ACROSS_MM[index] : TAG_ACROSS_MM[index];
        double x = FIELD_MM / 2 + (red ? -HIVE_X_FROM_CENTER_MM : HIVE_X_FROM_CENTER_MM) + across;

        double c = Math.cos(HIVE_TILT_RAD), s = Math.sin(HIVE_TILT_RAD);
        double out = cellUp ? TAG_ALONG_ARM_MM * c + TAG_BELOW_PIVOT_MM * s : TAG_ALONG_ARM_MM * c - TAG_BELOW_PIVOT_MM * s;
        double z = HIVE_PIVOT_Z_MM + (cellUp ? TAG_ALONG_ARM_MM * s : -TAG_ALONG_ARM_MM * s) - TAG_BELOW_PIVOT_MM * c;
        double y = FIELD_MM / 2 + (far ? -out : out);

        // RED keeps the numbers (polarity +1); BLUE flips them around the field center (polarity -1 = 180 deg turn).
        int polarity = allianceColor.getPolarity();
        x = FIELD_MM / 2 + polarity * (x - FIELD_MM / 2);
        y = FIELD_MM / 2 + polarity * (y - FIELD_MM / 2);
        return new double[]{x, y, z};
    }

    /** Tag height above the tiles, mm: the z part of tagFieldXYZ. The Hive vote uses it, so it needs no field map. */
    public static double cellTagHeightMm(boolean up) {
        double c = Math.cos(HIVE_TILT_RAD), s = Math.sin(HIVE_TILT_RAD);
        return HIVE_PIVOT_Z_MM + (up ? TAG_ALONG_ARM_MM * s : -TAG_ALONG_ARM_MM * s) - TAG_BELOW_PIVOT_MM * c;
    }

    /** 'A' or 'B' if the tag is on one of this alliance's own CELLs, else 0. */
    public static char ownCellOf(int id, AllianceColor allianceColor) {
        for (int a : cellATagIds(allianceColor)) if (a == id) return 'A';
        for (int b : cellBTagIds(allianceColor)) if (b == id) return 'B';
        return 0;
    }
}
