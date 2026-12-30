package org.firstinspires.ftc.teamcode.kalipsorobotics.configs;

import com.acmerobotics.dashboard.config.Config;

@Config
public class OdometryConfig {

    public static double alphaLinear = 0.9; //0.3
    public static double alphaTheta = 0.7; //0.7

    /** true = OctoQuad pods (OctoQuadOdo), false = drive-port encoders (DriveEncoderOdo). Read by OpModeUtilities.startOdometry. */
    public static boolean USE_OCTOQUAD = true;

    /**
     * true = OctoQuadOdo also reads the Control Hub IMU, the heading backup when the OctoQuad's gyro is outvoted (HeadingVote).
     * Off: that IMU dies mid-run (docs/robot/hardware-faults.md) and every read holds up the hub. Off means no backup.
     * The odometry comparison test reads it either way. Takes effect at the next init.
     */
    public static boolean USE_HUB_IMU = false;
}
