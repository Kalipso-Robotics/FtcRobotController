package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.PurePursuitConfig;

/**
 * Every number the pursuit package uses. The kS, kV and kA values come from FeedforwardTuner
 * and are never tuned by hand. The rest say how you want the robot to drive.
 */
@Config
public class DriveConstants {
    public static double FORWARD_KS = 0.6; // TODO-measure
    public static double FORWARD_KV = 0.0038; // TODO-measure
    public static double FORWARD_KA = 0.0008; // TODO-measure
    public static double STRAFE_KS = 0.9; // TODO-measure
    public static double STRAFE_KV = 0.0046; // TODO-measure
    public static double STRAFE_KA = 0.0010; // TODO-measure
    public static double TURN_KS = 0.7; // TODO-measure
    public static double TURN_KV = 0.0040; // TODO-measure
    public static double TURN_KA = 0.0008; // TODO-measure

    /** How far along the path the robot aims. Smaller tracks tighter, larger is smoother. */
    public static double LOOKAHEAD_MM = 150;
    /** How far before a corner the path starts to round it. 0 drives to the exact corner. */
    public static double CORNER_CUT_MM = 100;
    /** Grip limit: the most the wheels may accelerate, brake or corner. */
    public static double MAX_ACCEL_MM_S2 = 4500;
    public static double POSITION_TOLERANCE_MM = 50;
    public static double HEADING_TOLERANCE_DEG = 5;
    /** Share of the motors' top speed the path plans for. The rest is headroom for corrections. */
    public static double SPEED_FRACTION = 0.8;
    /** Volts added per mm/s the wheels are off their target speed. Lower it if the robot buzzes. */
    public static double VELOCITY_KP = 0.008;
    /** Speed toward the end pose, in mm/s per mm away from it. Lower it if the robot overshoots the end. */
    public static double POSITION_KP = 5;
    /** Turn rate, in rad/s per rad of heading error. Lower it if the heading wobbles. */
    public static double HEADING_KP = 5;

    static final double NOMINAL_VOLTS = 12;
    static final double SAMPLE_SPACING_MM = 25;

    public static DriveFeedforward feedforward() {
        return new DriveFeedforward(
                new DriveFeedforward.Axis(FORWARD_KS, FORWARD_KV, FORWARD_KA),
                new DriveFeedforward.Axis(STRAFE_KS, STRAFE_KV, STRAFE_KA),
                new DriveFeedforward.Axis(TURN_KS, TURN_KV, TURN_KA));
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
