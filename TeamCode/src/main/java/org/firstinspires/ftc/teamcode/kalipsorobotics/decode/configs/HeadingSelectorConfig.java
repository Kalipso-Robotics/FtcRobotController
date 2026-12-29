package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.filters.HeadingSelector;

/**
 * Settings for HeadingSelector, which keeps a gyro spike out of the robot's heading.
 * calibration/OdometryCalibration measures A, B and C and prints the lines to paste here.
 * Pattern source: OdometryConfig.
 */
@Config
public class HeadingSelectorConfig {

    public enum Mode {
        /** Not run. */
        OFF,
        /** Runs and logs what it would pick (tag Robot_HeadingSelector). The heading stays the OctoQuad's. */
        LOG_ONLY,
        /** Its pick is the robot's heading. */
        CONTROL
    }

    /**
     * Before CONTROL: measure A/B/C below, then check the out-of-range lines of a LOG_ONLY TeleOp.
     * Two known limits: a pod that stops counting makes the pods overrule a good gyro, and x/y still
     * take the few mm the board moves its tracking centre by during a spike (see OctoQuadOdo.updateAll).
     */
    public static Mode MODE = Mode.LOG_ONLY;

    /** A gyro is in range when it is within K sigma of the pods. */
    public static double K = 5;

    // sigma^2 = A^2 + (B * turn)^2 + (C * distance)^2
    /** Noise in one loop, degrees. Never below 0.1. */
    public static double OCTO_A_DEG = 0.1;            // TODO-measure
    /** Error from turning, degrees per degree. */
    public static double OCTO_B = 0.01;               // TODO-measure
    /** Error from driving, degrees per mm. */
    public static double OCTO_C_DEG_PER_MM = 0.001;   // TODO-measure

    /** The hub IMU as second choice. Off until its delay is measured: a late hub is worse than the pods.
     *  Costs a hub I2C read before every pose. */
    public static boolean HUB_ENABLED = false;
    public static double HUB_A_DEG = 0.1;             // TODO-measure
    public static double HUB_B = 0.01;                // TODO-measure
    public static double HUB_C_DEG_PER_MM = 0.001;    // TODO-measure

    /** The current values, in radians. */
    public static HeadingSelector.Limits limits() {
        return new HeadingSelector.Limits(K,
                HeadingSelector.Noise.ofDegrees(OCTO_A_DEG, OCTO_B, OCTO_C_DEG_PER_MM),
                HeadingSelector.Noise.ofDegrees(HUB_A_DEG, HUB_B, HUB_C_DEG_PER_MM),
                HUB_ENABLED);
    }
}
