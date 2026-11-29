package org.firstinspires.ftc.teamcode.kalipsorobotics.cvv2;

import com.acmerobotics.dashboard.config.Config;

/**
 * Every CV V2 number, dashboard-editable. MODE = OFF (default) means no V2 code runs and the robot is V1.
 * Values marked TODO-measure are guesses until measured on the robot.
 */
@Config
public class CvV2Config {
    public enum Mode { OFF, SHADOW, ACTIVE }

    /** OFF: V1 only. SHADOW: V1 drives, V2 only logs what it would do. ACTIVE: V2 drives. */
    public static Mode MODE = Mode.OFF;

    // ---- tracker (BallTracker) ----
    /** Existence decays as exp(-dt/TAU) while unobserved (balls get bumped away). TODO-measure */
    public static double TAU_SURVIVE_S = 30;
    /** Position random walk, mm^2 per second (bumps and rolls). TODO-measure */
    public static double Q_MM2_PER_S = 400;
    /** Camera pitch error -> range noise grows ~d^2. rad. TODO-measure from RaytracerFitTest residuals */
    public static double SIGMA_PITCH_RAD = 0.012;
    /** Camera yaw/bearing error -> lateral noise grows ~d. rad. TODO-measure */
    public static double SIGMA_BEARING_RAD = 0.01;
    /** Noise floor on both axes, mm (detector box jitter). TODO-measure */
    public static double SIGMA_FLOOR_MM = 15;
    /** Mahalanobis gate, chi^2 with 2 dof at 0.99. */
    public static double GATE_CHI2 = 9.21;
    /** Weight of -ln p(type) in the association cost. */
    public static double TYPE_MISMATCH_WEIGHT = 1.0;
    /** False detections per frame, and the ground area they spread over (clutter density = ratio). TODO-measure */
    public static double CLUTTER_PER_FRAME = 0.3;
    public static double CLUTTER_AREA_MM2 = 3.0e6;
    /** Birth existence = this * detector confidence. Below R_CONFIRM so one frame does not confirm a ball. */
    public static double R_BIRTH_PER_CONF = 0.4;
    public static double R_PRUNE = 0.05;
    public static double R_CONFIRM = 0.5;
    /** Dirichlet prior count per type (YELLOW, RED, BLUE). */
    public static double TYPE_PRIOR = 0.5;

    // ---- detection probability (DetectionModel.pD) ----
    public static double PD0 = 0.9; // TODO-measure: hit rate of a ball in the middle of the image
    /** pD ramps from 0 at the image edge to full this many px in (clipped boxes are dropped by the Raytracer). */
    public static double EDGE_TAPER_PX = 40;
    /** pD is full up to RANGE_FULL and 0 at RANGE_ZERO, linear between. TODO-measure */
    public static double RANGE_FULL_MM = 1800;
    public static double RANGE_ZERO_MM = 3200;
    /** Motion blur: pD *= exp(-|omega| / this). rad/s. TODO-measure */
    public static double OMEGA_BLUR_RAD_S = 3.0;
    /** A detection proves the ball was visible even where the model says pD ~ 0. */
    public static double PD_FLOOR_ON_HIT = 0.3;

    // ---- route planner (PickupRoutePlanner) ----
    /** Balls the DP considers (2^N states). 8 keeps it well under 50 ms. */
    public static int N_MAX = 8;
    /** Longest swath (pair spacing) treated as one pass, mm. */
    public static double L_MAX_MM = 900;
    /** Intake mouth width; a ball is in a swath when its centre is within (mouth - ball diameter)/2. TODO-measure */
    public static double INTAKE_MOUTH_MM = 300;
    /** Trapezoidal drive profile and turn rate. TODO-measure */
    public static double V_MAX_MM_S = 1200;
    public static double A_MAX_MM_S2 = 1500;
    public static double OMEGA_RAD_S = 4;
    /** Speed while driving through a swath, and the settle at each node. TODO-measure */
    public static double V_INTAKE_MM_S = 600;
    public static double STOP_S = 0.3;
    /** Points per second: tie-break toward shorter routes (score = points - EPS * time). */
    public static double EPS_TIME = 0.01;
    /** Extra pull toward the exit (0 = exit leg counted once, like any other driving). */
    public static double EXIT_WEIGHT = 0.0;
    /** Time the whole route may take, including the drive to the exit (shoot point). TODO-measure */
    public static double ROUTE_BUDGET_S = 8;

    // ---- replanning (VisionRouteAction) ----
    /** Replan when a planned ball's mean moves this far. */
    public static double REPLAN_MM = 120;
    /** Switch plans only if new > current * (1 + H) + DELTA. */
    public static double HYSTERESIS = 0.1;
    public static double HYSTERESIS_DELTA = 0.2;

    // ---- action ----
    public static int LOOK_FRAMES = 3;
    public static double LOOK_TIMEOUT_MS = 500;
    /** Drive past the last ball of a pass, mm. Same meaning as VisionPickupAction.OVERSHOOT_MM. */
    public static double OVERSHOOT_MM = 80;
    /** A multi-ball pass starts this far before its first ball, so the robot drives along the swath line. */
    public static double APPROACH_MM = 300;
    public static int MAX_STOPS = 6;
    /** Depth of the intake mouth region that counts as "taken in or driven over". TODO-measure */
    public static double INTAKE_MOUTH_DEPTH_MM = 80;
}
