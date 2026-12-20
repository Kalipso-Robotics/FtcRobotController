package org.firstinspires.ftc.teamcode.kalipsorobotics.localization;

import com.acmerobotics.dashboard.config.Config;

@Config
public class OdometryConfig {

    public static double alphaLinear = 0.9; //0.3
    public static double alphaTheta = 0.7; //0.7

    /** true = OctoQuad pods (OctoQuadOdo), false = drive-port encoders (Odometry). Read by OpModeUtilities.startOdometry. */
    public static boolean USE_OCTOQUAD = true;

    /** true = the OctoQuad odometry thread also reads the Control Hub gyro each tick into
     *  SharedData.getHubImu(). Off by default: an extra I2C read per tick (spec 005). */
    public static boolean PUBLISH_HUB_IMU = false;
}
