package org.firstinspires.ftc.teamcode.kalipsorobotics.configs;

import com.acmerobotics.dashboard.config.Config;

/**
 * TeleOp Hive collision assist: zones and tunables (CollisionAvoid has the logic). Units: mm, ms, field frame.
 *
 * Zones: four half circles, two on each Hive leg, mirrored about the field center, so both alliance frames get the same ones.
 * Their flat sides lie on the leg's outer edge and they bulge along X toward the field center. The bars that join the two
 * legs are above the robot, so they are not zones: the robot may drive along Y between the legs.
 */
@Config
public class CollisionAvoidConfig {
    // ---- Switch ----

    /** The assist is on when TeleOp starts. GP1 right-stick click toggles it. */
    public static boolean ENABLED_DEFAULT = false;

    // ---- Zones ----

    /** Field center to a half circle's flat side, along X: the outer edge of a Hive leg. */
    public static final double ZONE_OFFSET_X_MM = FieldConfig.HIVE_MAX_X - FieldConfig.FIELD_MM / 2;
    /** Field center to a half circle's center, along Y. At 12 in the two on a leg meet in its middle, so no part is left out. */
    public static final double ZONE_OFFSET_Y_MM = 12 * 25.4; // TODO-measure
    /** 12 in. The way through is 1256 - 2 * radius = 647 mm at its narrowest; the robot is 337 mm wide and 504 mm long. */
    public static double ZONE_RADIUS_MM = 12 * 25.4;

    // ---- Look ahead ----

    /** Also checks where the robot's Y velocity takes it in this time, so a faster robot starts to move over earlier. 0 = off. */
    public static double LOOKAHEAD_MS = 250; // TODO-measure
    /** Poses checked between now and LOOKAHEAD_MS. */
    public static int LOOKAHEAD_STEPS = 5;

    // ---- PID: mm of overlap along X -> drive power (PidNav units) ----

    /** 1/100: a full stick into a zone is cancelled at 100 mm of overlap. */
    public static double KP = 1.0 / 100; // TODO-measure
    public static double KI = 0;
    public static double KD = 0.1; // TODO-measure
    public static double MAX_POWER = 1;
}
