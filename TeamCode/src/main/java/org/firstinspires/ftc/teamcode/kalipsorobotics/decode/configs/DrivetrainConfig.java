package org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs;


import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;

@Config
public class DrivetrainConfig {

    public static final double MM_PER_TICK = 0.04977974424; //Effective Constant  DistanceMM/Ticks


    //  Calibration Instruction
//  (LeftTicks-RightTicks) * MM_PER_TICKS/Angle = TRACK_WIDTH_MM
    public static final double TRACK_WIDTH_MM = 310.1446862;


    //  Calibration Instruction **Y change should be ~0**
//  (BackTicks * MM_PER_TICK)/Angle = BACK_DISTANCE_TO_MID_ROBOT_MM
    public static final double BACK_DISTANCE_TO_MID_ROBOT_MM = -91.19632916;

    /** TeleOp only, read at INIT. Autos use FLOAT, because their path constants were tuned with it. Follower autos set it in DriveConstants. */
    public static DcMotor.ZeroPowerBehavior TELEOP_ZERO_POWER_BEHAVIOR = DcMotor.ZeroPowerBehavior.BRAKE;

    public static final RevHubOrientationOnRobot.LogoFacingDirection IMU_LOGO_FACING_DIRECTION = RevHubOrientationOnRobot.LogoFacingDirection.LEFT;
    public static final RevHubOrientationOnRobot.UsbFacingDirection IMU_USB_FACING_DIRECTION = RevHubOrientationOnRobot.UsbFacingDirection.UP;


}
