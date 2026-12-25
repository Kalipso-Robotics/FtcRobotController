package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.archive.PurePursuitConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.FollowerConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.MecanumConfig;

/**
 * Every number the pursuit package uses. The kS, kV and kA values come from FeedforwardTuner
 * and are never tuned by hand. The rest say how you want the robot to drive.
 */
@Config
public class DriveConstants {
    public static MecanumConfig DRIVE = new MecanumConfig()
            .frontLeft("fLeft", DcMotorSimple.Direction.REVERSE)
            .frontRight("fRight", DcMotorSimple.Direction.FORWARD)
            .backLeft("bLeft", DcMotorSimple.Direction.FORWARD)
            .backRight("bRight", DcMotorSimple.Direction.FORWARD)
            .size(PurePursuitConfig.WHEELBASE_LENGTH_MM / 25.4, PurePursuitConfig.TRACK_WIDTH_MM / 25.4)
            .whenStopped(DcMotor.ZeroPowerBehavior.FLOAT);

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

    public static double KS = 1.76;
    public static double KV = 0.00434;
    public static double KA = 0.001;

    /**
     * How far along the path the robot aims, and how far before a corner the path starts to
     * round it. Smaller tracks tighter, larger is smoother.
     */
    public static double LOOKAHEAD_MM = 150;
    /** Grip limit: the most the wheels may accelerate, brake or corner. */
    public static double MAX_ACCEL_MM_S2 = 4300;
    public static double POSITION_TOLERANCE_MM = 50;
    public static double HEADING_TOLERANCE_DEG = 5;
    /**
     * Fastest the robot drives along a path. The path also never plans more than SPEED_FRACTION
     * of what the motors can reach in that direction, so raising this past that changes nothing.
     */
    public static double MAX_SPEED_MM_S = 2000;
    /** Volts added per mm/s the wheels are off their target speed. Lower it if the robot buzzes. */
    public static double VELOCITY_KP = 0.008;
    /** Speed toward the end pose, in mm/s per mm away from it. Lower it if the robot overshoots the end. */
    public static double POSITION_KP = 5;
    /** Turn rate, in rad/s per rad of heading error. Lower it if the heading wobbles. */
    public static double HEADING_KP = 5;

    /** Share of the motors' top speed the path may plan for. The rest is headroom for corrections. */
    static final double SPEED_FRACTION = 0.8;
    static final double NOMINAL_VOLTS = 12;
    public static double SAMPLE_SPACING_MM = 25;

    public static DriveFeedforward feedforward() {
        return new DriveFeedforward(KS, KV, KA);
    }

    public static Kinematics kinematics() {
        return new MecanumKinematics(PurePursuitConfig.WHEELBASE_LENGTH_MM, PurePursuitConfig.TRACK_WIDTH_MM);
    }

    /** kP times the error, but never faster than the robot can brake from at maxDecel. */
    static double approachSpeed(double error, double kP, double maxDecel) {
        double distance = Math.abs(error);
        double brakingStartsAt = maxDecel / (kP * kP);
        double speedLostToBlend = maxDecel / kP;
        double speed = distance <= brakingStartsAt
                ? kP * distance
                : Math.sqrt(2 * maxDecel * distance - speedLostToBlend * speedLostToBlend);
        return Math.copySign(speed, error);
    }
}
