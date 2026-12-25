package org.firstinspires.ftc.teamcode.kalipsorobotics.navigation.archive;

import com.acmerobotics.dashboard.config.Config;

/**
 * The numbers that control AdaptivePurePursuitAction, all in one place.
 *
 * MEASURED values describe the robot. Get them from a test (drive/spin the robot and log it),
 * not by guessing. They only change when the robot changes (new motors, wheels, weight).
 *
 * TUNED values are how you want the robot to drive. These are the ones to adjust on the field.
 *
 * Everything else in AdaptivePurePursuitAction (path smoothing, velocity filter, the stall check
 * at in-place turns) is internal and should not need touching.
 *
 * @Config makes these show up on the dashboard. Changes there are not saved: copy good values
 * back into this file. Changes apply to moves built after the change, plus the live controller.
 */
@Config
public class PurePursuitConfig {

    // ===================== MEASURED: describe the robot =====================

    /** Feedforward power per mm/s of wheel speed. */
    public static double K_V = 0.0003283;
    /**
     * Feedforward power that just overcomes friction, added in the direction a wheel turns.
     * 0 = off. Measure K_S, K_V and K_A together with DriveSysIdTuner and use all three together.
     */
    public static double K_S = 0.2022;
    /** Top wheel speed at full power, mm/s. Used to estimate path time. */
    public static double MAX_WHEEL_VELOCITY = 3125;
    /** Feedforward power per mm/s^2 of acceleration. */
    public static double K_A = 0.00003197;
    /** Max acceleration of the robot, mm/s^2. Lower it if the robot struggles to accelerate or slips. */
    public static double MAX_ACCELERATION = 4500;
    /**
     * Max deceleration of the robot, mm/s^2 (positive number). Measure it: drive at full speed,
     * cut power with BRAKE zero-power behavior, and log how fast the speed drops.
     * NOT YET MEASURED: 4500 is a placeholder equal to MAX_ACCELERATION, so braking is unchanged.
     */
    public static double MAX_DECELERATION = 4500;
    /** Max turning speed, rad/s. */
    public static double MAX_ANGULAR_VELOCITY = 9.53;
    /** Front wheel to back wheel, mm. */
    public static double WHEELBASE_LENGTH_MM = 232.414;
    /** Left wheel to right wheel, mm. */
    public static double TRACK_WIDTH_MM = 264.03;
    /** Smallest turning wheel speed, mm/s: below this the robot doesn't turn at all (friction). */
    public static double MIN_TURN_WHEEL_VELOCITY = 160.0;
    /** Smallest motor power the drivetrain is sent: below this the motors don't move the robot. */
    public static double MIN_MOTOR_POWER = 0.05;

    // ===================== TUNED: how the robot should drive =====================

    /** Top driving speed, mm/s. Lower if it overshoots or skids in curves; raise if slow on straights. */
    public static double PATH_MAX_VELOCITY = 2100;
    /** Speed correction gain. Raise for tighter speed tracking; lower if it jitters/hunts. */
    public static double K_P = 0.0006;
    /** How fast to take curves. Lower if it cuts corners or skids; raise if it slows too much in gentle curves. */
    public static double CORNER_SPEED_K = 2.5;
    /** Fraction of MAX_DECELERATION used to slow down before stops. Lower = gentler, earlier braking. */
    public static double STOPPING_ACCEL_FRACTION = 0.5;

    public static double K_B = 0.0;

    /** Default lookahead radius, mm. Bigger = smoother but cuts corners more. Per move: setLookAheadRadius(). */
    public static double LOOK_AHEAD_RADIUS_MM = 150;
    /**
     * Default final search radius, mm. Per move: setFinalSearchRadiusMM(). Inside this distance of
     * the final point the robot switches to plain PID (FINAL_PID_* below). With USE_FINAL_PID off
     * it is the "close enough" distance and the move just ends there.
     */
    public static double FINAL_POSITION_TOLERANCE_MM = 50;

    /** true = PID to the final point inside the final search radius. false = old behavior. */
    public static boolean USE_FINAL_PID = true;
    /** Final PID: motor power per mm of position error. Raise if slow to close in; lower if it overshoots. */
    public static double FINAL_PID_XY_P = 1.0 / 350.0;
    /** Final PID: integral gain on position error. Raise a little if it stops just short of the point. */
    public static double FINAL_PID_XY_I = 0.0;
    /** Final PID: derivative gain on position error (power per mm/ms). Raise if it arrives too fast and overshoots. */
    public static double FINAL_PID_XY_D = 0.0;
    /** Final PID: motor power per radian of heading error. */
    public static double FINAL_PID_ANGLE_P = 1.0 / Math.toRadians(90);
    /** Final PID: smallest power sent to the strongest wheel, so the robot doesn't stall just short. Lower if it hunts. */
    public static double FINAL_PID_MIN_POWER = 0.12;
    /** Final PID: the move finishes this close to the final point, mm (or at the final search radius if that is smaller). */
    public static double FINAL_PID_POSITION_TOLERANCE_MM = 10;
    /** Final PID: longest it may run, ms. After this the move finishes wherever the robot is. */
    public static double FINAL_PID_TIMEOUT_MS = 1000;
    /** Default "close enough" to the final heading, degrees. Per move: setFinalAngleLockingThresholdDeg(). */
    public static double FINAL_ANGLE_TOLERANCE_DEG = 5;
    /** Heading tolerance at in-place turns marked followAngleTight, degrees. */
    public static double TIGHT_TURN_ANGLE_TOLERANCE_DEG = 5;
    /** Heading tolerance at other in-place turns, degrees. */
    public static double LOOSE_TURN_ANGLE_TOLERANCE_DEG = 10;
    /** The move won't finish while the robot is faster than this, mm/s, so it doesn't coast past the end. */
    public static double FINISH_MAX_VELOCITY_MM_PER_S = 150.0;

    /** Default time limit per move, ms, so a move that never finishes can't hang the auto. Per move: setMaxTimeOutMS(). */
    public static double DEFAULT_TIMEOUT_MS = 15000;
    /** If the robot is farther than this from where a precomputed path starts, the path is replanned, mm. */
    public static double REPLAN_DISTANCE_MM = 300;

    /** Turn gain while following the path: fraction of MAX_ANGULAR_VELOCITY per radian of heading error. */
    public static double ANGLE_P = 1.2 / Math.toRadians(90);
    /**
     * Turn damping while following the path: fraction of MAX_ANGULAR_VELOCITY per rad/s of heading error change.
     * Raise if the heading overshoots or wobbles; lower if turns get slow or twitchy. 0 = off.
     */
    public static double ANGLE_D = 0.00001;
    public static double DRIVE_VOLTAGE_COMP_EXPONENT = 1.0; // 0 disables

    // ===================== DERIVED: computed from the values above, don't set =====================

    /** Wheel travel per radian of robot rotation, mm/rad. */
    public static double kOmega() {
        return Math.hypot(WHEELBASE_LENGTH_MM, TRACK_WIDTH_MM) / 2;
    }

    /** Acceleration used when braking for stops, mm/s^2. */
    public static double stoppingAccel() {
        return MAX_DECELERATION * STOPPING_ACCEL_FRACTION;
    }

    private PurePursuitConfig() {}
}
