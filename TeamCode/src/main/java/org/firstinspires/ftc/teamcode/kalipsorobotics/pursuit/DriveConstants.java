package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.DrivetrainConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.archive.PurePursuitConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.FollowerConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.MecanumConfig;

/**
 * Every number the path follower uses. We measure and tune in mm, and the follower works in inches,
 * so each number is written as mm and converted. FollowerConfig says what each one does.
 */
@Config
public class DriveConstants {
    /** FLOAT in auto, because the numbers below were tuned with it. */
    public static MecanumConfig DRIVE = new MecanumConfig()
            .frontLeft("fLeft", Direction.REVERSE)
            .frontRight("fRight", Direction.FORWARD)
            .backLeft("bLeft", Direction.FORWARD)
            .backRight("bRight", Direction.FORWARD)
            .size(PurePursuitConfig.WHEELBASE_LENGTH_MM / 25.4, PurePursuitConfig.TRACK_WIDTH_MM / 25.4)
            .stopInAuto(ZeroPowerBehavior.FLOAT)
            .stopInTeleOp(DrivetrainConfig.TELEOP_ZERO_POWER_BEHAVIOR);

    /** kS, kV and kA come from FeedforwardPathFollowCalibration and are never tuned by hand. */
    public static FollowerConfig FOLLOWER = new FollowerConfig(1.76, 0.00434 * 25.4, 0.001 * 25.4);

    static {
        FOLLOWER.lookahead = 150 / 25.4;
        FOLLOWER.maxSpeed = 2000 / 25.4;
        FOLLOWER.maxAccel = 4300 / 25.4;
        FOLLOWER.positionTolerance = 50 / 25.4;
        FOLLOWER.headingToleranceDegrees = 5;
        FOLLOWER.timeoutSeconds = 15;
        FOLLOWER.velocityKp = 0.008 * 25.4;
        FOLLOWER.positionKp = 5;
        FOLLOWER.headingKp = 5;
        FOLLOWER.speedFraction = 0.8;
        FOLLOWER.nominalVolts = 12;
        FOLLOWER.frictionFadeSpeed = 50 / 25.4;
    }
}
