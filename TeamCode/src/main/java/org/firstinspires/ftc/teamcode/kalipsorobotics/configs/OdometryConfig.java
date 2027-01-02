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

    /**
     * true = the turret and the flywheel / hood aim from where the robot will be PREDICTION_MS from now (PosePredictor).
     * false = from where it is. Live on the dashboard. No effect on a robot standing still, or while SOTM is on (it has its own lead).
     */
    public static boolean USE_PREDICTED_POSE = true;
    /** How far ahead, ms. Should match how late the turret and flywheel are. Too high: the aim overshoots when the robot brakes or turns. */
    public static double PREDICTION_MS = 80; // TODO-measure
    /** Write predicted and current position, RPS and turret angle to RobotLogs/AimLog_<date>.csv (actions/turret/AimLog). */
    public static boolean AIM_LOG = true;
}
