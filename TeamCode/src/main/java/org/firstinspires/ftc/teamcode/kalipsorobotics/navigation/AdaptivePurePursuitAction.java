package org.firstinspires.ftc.teamcode.kalipsorobotics.navigation;


import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.DoneStateAction;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.Odometry;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Vector;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.lang.ref.WeakReference;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Iterator;
import java.util.List;
import java.util.Optional;
import java.util.stream.Collectors;

public class AdaptivePurePursuitAction extends IPurePursuitAction {

    // Every instance registers itself here (weakly, so a dead OpMode's actions can still be
    // garbage collected) so an OpMode can front-load path planning during init without having
    // to name each action it built - see runPrecomputeStepForAll().
    private static final List<WeakReference<AdaptivePurePursuitAction>> INSTANCES =
            Collections.synchronizedList(new ArrayList<WeakReference<AdaptivePurePursuitAction>>());

    private static final double MIN_TURN_WHEEL_VELOCITY = 160.0;
    DriveTrain driveTrain;
//    Odometry wheelOdometry;

    List<Position> pathPoints = new ArrayList<Position>();

    Path path;
    static private double LOOK_AHEAD_RADIUS_MM = 150;

    private double currentLookAheadRadius;
    static final private double LAST_RADIUS_MM = 50;
    static final private double REPLAN_DISTANCE_MM = 300;

    private Position currentPosition = new Position(SharedData.getOdometryWheelIMUPosition());

    Optional<Position> follow;
    Optional<Position> prevFollow;

    private double lastSearchRadius = LAST_RADIUS_MM;

    private double finalAngleLockingThreshholdDeg = 5;
    private double tightAngleLockingThresholdDeg = 5;
    private double looseAngleLockingThresholdDeg = 10;

    int maxCheckDoneCounter = 1;
    int checkDoneCounter = 0;

    private double startTimeMS = System.currentTimeMillis(); // when driving started; the timeout counts from here
    private boolean driveStarted = false;
    private double actionStartTimeMS = -1; // first update(), for logging how long match-time planning took
    // Safety net so a move that never meets its finish conditions can't hang the auto forever.
    // Longer than any real move (longest explicit timeout is 11000 in ShootSecondAuto); override per move.
    private double maxTimeOutMS = 15000;

    private Position lastPosition;
    private double lastMilli = 0;
    ElapsedTime timeoutTimer;

    private double currentVelocityMmPerS;
    private double filteredVelocityMmPerS = 0;
    private final double FILTER_SMOOTHING_FACTOR = 0.6; // A value between 0.0 and 1.0 0.8
    private static final double VELOCITY_DEADBAND = 5.0;
    // Don't declare done while still moving faster than this, otherwise setPower(0) at the
    // end point leaves the robot coasting/skidding past it.
    private static final double FINISH_MAX_VELOCITY_MM_PER_S = 150.0;

    List<Position> injectedPathPoints = new ArrayList<>();
    private Path injectSourcePath = null; // robot start + pathPoints, captured when injection begins
    private IPurePursuitAction planStartFrom = null; // if set, plan from this action's last point
    private Position planStartPosition = null; // if set, plan from here (wins over planStartFrom): see setPlanStartPosition
    private boolean startChecked = false; // whether the robot was checked to be at the planned start
    private boolean skipStartCheck = false; // set after a replan: the start is stale by design, don't replan again
    private int pointInject = 0;
    private double injectDistance = 0;
    private int segInject = 0;
    private boolean injectDone = false;

    private boolean hasStartedPrecompute = false;

    Path newPath = null;
    private boolean finishedCurrentLoop = false;
    private final double SMOOTHER_A = 0.75; // 0.25
    private final double SMOOTHER_B = 1 - SMOOTHER_A;
    private final double SMOOTHER_CORNER_PULL = 5.0;
    private final double SMOOTHER_TOLERANCE = 5.0; // 0.025 (only seeds `change` so the first pass runs)
    private final double SMOOTHER_PER_POINT_TOLERANCE = 1; // mm of movement per point per pass
    private double change = SMOOTHER_TOLERANCE;
    private int smootherI = 1;
    private int smootherJ = 0;
    private int smootherPasses = 0;
    private boolean smootherDone = false;

    private int calcDistanceIndex = 0;
    private boolean calcDistanceDone = false;

    private int calcVAIndex = -1;
    private boolean calcVelocityAccelDone = false;
    private int calcTimeIndex = 0;
    private boolean calcTimeDone = false;
    private double calcTimePrevVelocity = 0;  // mm/s, accel-capped velocity at calcTimeIndex - 1
    private double calcTimeTotalSec = 0;
    private double estimatedPathTimeMS = -1; // set once calcTimeDone, -1 until then
    private double lastUpdateTime;
    private final double lastHeadingError = 0;

    private int progressIndex = 0;
    private int lookaheadBarrierIndex = -1;
    private boolean barrierSatisfied = false;
    // In-place-turn waypoint ("barrier") tolerances. The robot often ends its turn a few cm off the
    // barrier point and can't close the gap: the braking speed sqrt(2*a*d) gives too little power to
    // strafe from a standstill, so it sat there until the move's timeout (ShootSecondAuto 2026-11-28:
    // stalled 40.8 mm away for 10 s). Accept the barrier when close enough, or when the heading is
    // right and the robot has stopped moving near it.
    private static final double BARRIER_POSITION_TOLERANCE_MM = 50;
    private static final double BARRIER_STALL_DISTANCE_MM = 100;  // stall fallback only applies this close
    private static final double BARRIER_STALL_MOVE_MM = 1.0;      // moved less than this in a loop = not moving
    private static final double BARRIER_STALL_TIME_MS = 300;
    private double barrierStallStartMs = -1;

//    //TUNING NUMBERS: USE DATA ABOUT ROBOT old
//    private final double PATH_MAX_VELOCITY = 2100; // If the robot overshoots or skids in curves → lower it, if the robot is slow or choppy in straightaways → raise it
//    // If robot cuts corners or skids → reduce K, if robot slows down too much in gentle curves → increase K
//    private final double MAX_ACCELERATION = 4750; // mm/s^2, maximum acceleration of the robot, 6000
//    private final double MAX_ACCELERATION_FINAL = MAX_ACCELERATION / 3; // mm/s^2
//    // If the robot struggles to accelerate → lower a, if it's too conservative and slow → raise a
//    private final double MAX_ANGULAR_VELOCITY = 10.0; //rad/s, maximum turning velocity of the robot 5.5
//
//    private final double WHEELBASE_LENGTH = 9.125*25.4; //front wheel to back wheel
//    private final double TRACK_WIDTH = 12.5*25.4; //side to side
//    private final double K_p = 0.000022; // 0.00002
//    private final double K_a = 0.000012; // 0.001
//    private final double K_v = 0.00045; // 0.00036 0.00225
//    private final double K = 3.0; //based on how slow you want the robot to go around turns, 1000

    //TUNING NUMBERS: USE DATA ABOUT ROBOT new
    private final double PATH_MAX_VELOCITY = 2100; // 2200 If the robot overshoots or skids in curves → lower it, if the robot is slow or choppy in straightaways → raise it
    // If robot cuts corners or skids → reduce K, if robot slows down too much in gentle curves → increase K
    private final double MAX_ACCELERATION = 4500; // mm/s^2, maximum acceleration of the robot, 6220
    private final double MAX_ACCELERATION_FINAL = MAX_ACCELERATION / 2; // mm/s^2
    // If the robot struggles to accelerate → lower a, if it's too conservative and slow → raise a
    private final double MAX_ANGULAR_VELOCITY = 9.53; //rad/s, maximum turning velocity of the robot 12.8

    private final double WHEELBASE_LENGTH = 232.414; //front wheel to back wheel
    private final double TRACK_WIDTH = 264.03; //side to side
    private final double K_p = 0.000075; // 0.000021, 0.00002
    private final double K_a = 0.00001; // 0.001
    private final double K_v = 0.00032; // 0.00036 0.00225
    private final double K = 2.5; //based on how slow you want the robot to go around turns, 1000

    private final double K_OMEGA = Math.sqrt(MathFunctions.square(WHEELBASE_LENGTH) + MathFunctions.square(TRACK_WIDTH)) / 2; // mm/rad, wheel travel per radian of rotation
    private final double MAX_WHEEL_VELOCITY = 1 / K_v; // mm/s, wheel velocity where K_v alone reaches full power

    /*
    * ↑ Raising K_p
    * Pros: tighter tracking, smaller steady‐state velocity error.
    * Cons: if too high, oscillations or a chattery response as bot constantly “hunts” target speed.
    * ↓ Lowering K_p
    * Pros: smoother, less jitter.
    * Cons: larger lag and steady‐state error (always run a bit slower than commanded).
    */

    /*
    * ↑ Raising K_v
    * Pros: hit your commanded speed more easily, even on hills or friction.
    * Cons: if too high, outputs will clip at ±1.0 and corners of profile will get “flattened” or overshoot.
    * ↓ Lowering K_v
    * Pros: less risk of raw saturation, more graceful cornering of your velocity trapezoid.
    * Cons: if too low, visibly struggle to reach or hold top speed, even when unloaded.
    */

    /*
    * ↑ Raising K_a
    * Pros: helps overcome inertia and get those velocity ramps on‐profile.
    * Cons: if too high, spikes in power when path curvature or speed changes, which can feel jerky.
    * ↓ Lowering K_a
    * Pros: smoother, avoids power‐spikes.
    * Cons: may feel sluggish at the beginning of each motion segment or in tight decelerations.
     */

    ElapsedTime actionTimer;
    ElapsedTime timer;

    double loops = 0;
    double smootherLoops = 0;

    public AdaptivePurePursuitAction(DriveTrain driveTrain) {
        this.driveTrain = driveTrain;
//        this.wheelOdometry = wheelOdometry;

        this.timeoutTimer = new ElapsedTime();
        lastUpdateTime = timeoutTimer.milliseconds();

        this.follow = Optional.empty();
        this.prevFollow = Optional.empty();

        this.dependentActions.add(new DoneStateAction());

        this.actionTimer = new ElapsedTime();
        this.timer = new ElapsedTime();

        // By default, assume this move follows the adaptive move constructed just before it, so
        // it can be planned ahead from that move's end. Override with setPlanStartFrom().
        synchronized (INSTANCES) {
            this.planStartFrom = INSTANCES.isEmpty() ? null : INSTANCES.get(INSTANCES.size() - 1).get();
            INSTANCES.add(new WeakReference<>(this));
        }
    }

    /**
     * Runs one incremental precompute step on every AdaptivePurePursuitAction that has been
     * constructed and is still alive. Call it from an OpMode's wait-for-start loop so path
     * injection/smoothing/velocity profiling is finished before START is pressed instead of
     * burning match-time ticks. Actions with no points yet and actions
     * that are already fully precomputed are skipped, so this is safe to spam every loop.
     */
    public static void runPrecomputeStepForAll() {
        if (precomputeStartMs < 0) {
            precomputeStartMs = System.currentTimeMillis();
        }
        synchronized (INSTANCES) {
            for (Iterator<WeakReference<AdaptivePurePursuitAction>> it = INSTANCES.iterator(); it.hasNext(); ) {
                AdaptivePurePursuitAction action = it.next().get();
                if (action == null) {
                    it.remove();
                    continue;
                }
                if (action.getPathPoints().isEmpty() || action.isPrecomputeDone()) {
                    continue;
                }
                action.runPrecomputeStep();
            }
        }
    }

    /**
     * One telemetry line for init: how many paths are planned, and whether it is safe to press START.
     * A path that is not planned by START gets planned during the match, and the robot waits for it.
     */
    // Init planning timer for precomputeStatus(): first runPrecomputeStepForAll() call -> all paths planned. -1 = not yet.
    private static long precomputeStartMs = -1;
    private static long precomputeDoneMs = -1;

    public static String precomputeStatus() {
        int total = 0;
        int done = 0;
        synchronized (INSTANCES) {
            for (WeakReference<AdaptivePurePursuitAction> ref : INSTANCES) {
                AdaptivePurePursuitAction action = ref.get();
                if (action == null || action.getPathPoints().isEmpty()) {
                    continue;
                }
                total++;
                if (action.isPrecomputeDone()) {
                    done++;
                }
            }
        }
        if (done >= total) {
            if (precomputeDoneMs < 0 && precomputeStartMs >= 0) {
                precomputeDoneMs = System.currentTimeMillis();
                final int n = total;
                KLog.d("ppDebug", () -> "event=allPathsPlanned paths=" + n + " ms=" + (precomputeDoneMs - precomputeStartMs));
            }
            String time = precomputeDoneMs >= 0 ? String.format(" in %.1f s", (precomputeDoneMs - precomputeStartMs) / 1000.0) : "";
            return "===== ALL PATHS PLANNED (" + done + "/" + total + time + ") - READY, PRESS START =====";
        }
        precomputeDoneMs = -1; // a path was added or replanned since: not done any more
        String time = precomputeStartMs >= 0 ? String.format(", %.1f s so far", (System.currentTimeMillis() - precomputeStartMs) / 1000.0) : "";
        return "===== PLANNING PATHS " + done + "/" + total + time + " - WAIT, DO NOT PRESS START =====";
    }

    /** True when every registered action with a real path has finished precomputing. */
    public static boolean allPrecomputeDone() {
        synchronized (INSTANCES) {
            for (WeakReference<AdaptivePurePursuitAction> ref : INSTANCES) {
                AdaptivePurePursuitAction action = ref.get();
                if (action != null && !action.getPathPoints().isEmpty() && !action.isPrecomputeDone()) {
                    return false;
                }
            }
        }
        return true;
    }

    /**
     * Drops every registered instance. Statics survive between OpMode runs on the robot
     * controller, so this is called at init (see KOpMode.initializeRobot) to avoid precomputing
     * paths that belong to a previous run's dead DriveTrain.
     */
    public static void clearInstanceRegistry() {
        INSTANCES.clear();
        precomputeStartMs = -1;
        precomputeDoneMs = -1;
    }

    public boolean isPrecomputeDone() {
        return injectDone && smootherDone && calcDistanceDone && calcVelocityAccelDone && calcTimeDone;
    }

    @Override
    public List<Position> getPathPoints() {
        return pathPoints;
    }

    @Override
    public void setIsDone(boolean isDone) {
        this.isDone = isDone;
        if (isDone) {
            driveTrain.setPower(0);
        }
    }

    public void reset() {
        // Reset all boolean flags
        isDone = false;
        hasStarted = false;
        driveStarted = false;
        injectDone = false;
        smootherDone = false;
        calcDistanceDone = false;
        calcVelocityAccelDone = false;
        calcTimeDone = false;
        estimatedPathTimeMS = -1;

        // Clear and reset data structures
        injectedPathPoints.clear();
        injectSourcePath = null;
        startChecked = false;
        path = null;
        newPath = null;
        follow = Optional.empty();
        prevFollow = Optional.empty();

        // Reset counters and temporary values
        pointInject = 0;
        injectDistance = 0;
        segInject = 0;
        finishedCurrentLoop = false;
        change = SMOOTHER_TOLERANCE;
        smootherI = 1;
        smootherJ = 0;
        smootherPasses = 0;
        calcDistanceIndex = 0;
        calcVAIndex = -1;
        calcTimeIndex = 0;
        calcTimePrevVelocity = 0;
        calcTimeTotalSec = 0;
        lastMilli = 0;
        lastPosition = null; // or new Position(...)
        lookaheadBarrierIndex = -1;
        barrierSatisfied = false;
        barrierStallStartMs = -1;

        // Reset timers
        timeoutTimer.reset();
        lastUpdateTime = timeoutTimer.milliseconds();
        actionTimer.reset();
        timer.reset();
    }

    @Override
    public void rebuildPath() {
        if ((path != null) && hasStarted) {
            path = new Path(pathPoints);
            prevFollow = Optional.empty();
            KLog.d("PurePursuitAction", () -> "Path rebuilt with " + pathPoints.size() + " points");
        }
    }

    private void targetPosition(Position target, Position currentPos, int closestIndex) {

        double velocity;
        double acceleration;

        boolean targetIsBarrier = lookaheadBarrierIndex > 0
                && Vector.between(target, path.getPoint(lookaheadBarrierIndex)).getLength() < 1e-6;

        if (Vector.between(target, path.getLastPoint()).getLength() < 1e-6 || targetIsBarrier) {
            // Kinematic braking: velocity tapers to 0 as distance to stop point shrinks.
            // Without this, targetPosition uses the closest *path point's* profile velocity
            // (e.g. 520 mm/s at point 8) to drive toward a waypoint only a few mm away,
            // causing overshoot and violent oscillation.
            double distanceToTarget = Vector.between(currentPos, target).getLength();
            velocity = Math.sqrt(2 * MAX_ACCELERATION_FINAL * distanceToTarget);
            acceleration = 0;

        } else {
//            velocity = target.getVelocity();
            closestIndex = Math.max(1, closestIndex);

            // At the turning waypoint itself the profile velocity is ~0, giving zero motor
            // output and leaving the robot stuck. Step one index ahead to bootstrap
            // acceleration onto the return leg.
            if (lookaheadBarrierIndex > 0 && closestIndex == lookaheadBarrierIndex) {
                closestIndex = Math.min(closestIndex + 1, path.numPoints() - 1);
            }

            Position closestPoint = path.getPoint(closestIndex);
            velocity = closestPoint.getVelocity();
            acceleration = closestPoint.getAcceleration();

            double stopDist = (lookaheadBarrierIndex > 0 && closestIndex < lookaheadBarrierIndex)
                    ? path.getPoint(lookaheadBarrierIndex).getDistanceAlongPath() - closestPoint.getDistanceAlongPath()
                    : path.getLastPoint().getDistanceAlongPath() - closestPoint.getDistanceAlongPath();
            velocity = Math.min(velocity, Math.sqrt(2 * MAX_ACCELERATION_FINAL * Math.max(0, stopDist)));
        }

        double robotAngle = currentPos.getTheta();
        KLog.d("ppDebug", () -> "robotAngle: " + robotAngle);

        // Robot‑relative vector to lookahead (in meters)
        double dx = target.getX() - currentPos.getX();
        double dy = target.getY() - currentPos.getY();

        // Rotate into robot frame
        double x_r =  Math.cos(robotAngle)*dx + Math.sin(robotAngle)*dy;
//        Log.d("ppDebug", "x_r: " + x_r);
        double y_r = -Math.sin(robotAngle)*dx + Math.cos(robotAngle)*dy;
//        Log.d("ppDebug", "y_r: " + y_r);

        double headingError = Math.atan2(y_r, x_r);
        // Choose speeds
//        double cosHE = Math.cos(headingError);
//        Log.d("ppDebug", "cosHE: " + cosHE);
//
//        double vx = velocity * cosHE;
//        double vy = velocity * Math.sin(headingError);

        // The vector to the lookahead point in the robot's local frame
        // This vector has components (x_r, y_r).
        double lookaheadDist = Math.sqrt(x_r * x_r + y_r * y_r);

        // If we're far from the target, scale the velocities based on the lookahead vector.
        // This is the true Pure Pursuit approach for linear velocity.
        double vx;
        double vy;
        if (lookaheadDist > 1e-6) {
            vx = velocity * (x_r / lookaheadDist);
            vy = velocity * (y_r / lookaheadDist);
        } else {
            vy = 0;
            vx = 0;
        }

        double angleError = MathFunctions.angleWrapRad(
                target.getTheta() - currentPos.getTheta()
        );

        if (!Double.isFinite(angleError)) {
            angleError = 0.0;
        }

//        Log.d("ppDebug", "angleError: " + angleError);
//        Log.d("ppDebug", "headingError: " + headingError);

        // Calculate the desired angular velocity based on the PID output
        double omegaAngularVelocity = target.getPidAngleAdaptive().getPower(angleError) * MAX_ANGULAR_VELOCITY; // This is in rad/s

        // Convert the desired angular velocity (rad/s) into a linear velocity (mm/s)
        double omega = omegaAngularVelocity * K_OMEGA; // This is now in mm/s

        if (!Double.isFinite(omega)) {
            omega = 0.0;
        } else if (Math.abs(omega) < MIN_TURN_WHEEL_VELOCITY) {
            omega = Math.copySign(MIN_TURN_WHEEL_VELOCITY, omega);
        }

        KLog.d("ppDebug", () -> "vx: " + vx);
        KLog.d("ppDebug", () -> "vy: " + vy);
        double finalOmega = omega;
        KLog.d("ppDebug", () -> "omega: " + finalOmega);

//        double fLeftVelocity = vx + vy + ((WHEELBASE_LENGTH + TRACK_WIDTH) / 2) * omega;
//        double bLeftVelocity = vx - vy + ((WHEELBASE_LENGTH + TRACK_WIDTH) / 2) * omega;
//        double fRightVelocity = vx - vy - ((WHEELBASE_LENGTH + TRACK_WIDTH) / 2) * omega;
//        double bRightVelocity = vx + vy - ((WHEELBASE_LENGTH + TRACK_WIDTH) / 2) * omega;

        double fLeftVelocity = vx + vy + omega;
        double bLeftVelocity = vx - vy + omega;
        double fRightVelocity = vx - vy - omega;
        double bRightVelocity = vx + vy - omega;

        KLog.d("wheels", () -> "fLeftVelocity: " + fLeftVelocity);
        KLog.d("wheels", () -> "bLeftVelocity: " + bLeftVelocity);
        KLog.d("wheels", () -> "fRightVelocity: " + fRightVelocity);
        KLog.d("wheels", () -> "bRightVelocity: " + bRightVelocity);

        KLog.d("ppDebug", () -> "acceleration: " + acceleration);

        double fLeftPower = calculateMotorOutput(fLeftVelocity, acceleration);
        double bLeftPower = calculateMotorOutput(bLeftVelocity, acceleration);
        double fRightPower = calculateMotorOutput(fRightVelocity, acceleration);
        double bRightPower = calculateMotorOutput(bRightVelocity, acceleration);

//        double max = Math.max(1.0, Math.max(Math.abs(fLeftPower),
//                Math.max(Math.abs(bLeftPower), Math.max(Math.abs(fRightPower), Math.abs(bRightPower)))));
//
//        fLeftPower /= max;
//        bLeftPower /= max;
//        fRightPower /= max;
//        bRightPower /= max;

        KLog.d("wheels", () -> String.format("Motor powers: FL=%.3f, FR=%.3f, BL=%.3f, BR=%.3f",
            fLeftPower, fRightPower, bLeftPower, bRightPower));

        driveTrain.setPowerWithRangeClippingMinThreshold(fLeftPower, fRightPower, bLeftPower, bRightPower, 0.05);

        double finalVelocity = velocity;
        KLog.d("ppDebug", () -> String.format("Target vel=%.1f mm/s, Current vel=%.1f mm/s, Accel=%.1f mm/s²",
                finalVelocity, filteredVelocityMmPerS, acceleration));

        prevFollow = Optional.of(target);
    }

    // Path-planning (inject/smooth/distance/velocity-accel) is expensive and was previously
    // gated behind dependentActionsDone(), wasting time after dependents finished. This lets
    // update() run while blocked so the path is already built by the time dependents complete.
    @Override
    protected void precomputeWhileBlocked() {

        loops++;

        if(!hasStartedPrecompute) {
            reset();
            hasStartedPrecompute = true;
        }

        if (!injectDone) {
            injectPoints();
            return;
        }

        // Build the injected path once (reset() nulls it) instead of every call.
        if (path == null) {
            path = new Path(injectedPathPoints);
        }

        if (!smootherDone) {
            smoother(path);
            return;
        }
        path = newPath;

        if (injectDone && smootherDone && !calcDistanceDone) {
            calculateDistanceAlongPath(path);
            KLog.d("ppDebug", () -> "calc distance done");
            return;
        }

        if (injectDone && smootherDone && calcDistanceDone && !calcVelocityAccelDone) {
            calculateVelocityAcceleration(path);
            if (calcVelocityAccelDone && lookaheadBarrierIndex == -1) {
                for (int i = 1; i < path.numPoints() - 1; i++) {
                    if (path.getPoint(i).getVelocity() < 1.0) {
                        // The point *before* an in-place-rotation waypoint sits at the same
                        // (x,y), so it also decelerates to ~0 velocity (zero distance to
                        // decelerate over) even though it isn't itself the turn target. Skip
                        // ahead past it so we lock onto the LAST point in this same-position
                        // near-zero-velocity run - the final required heading - not an
                        // intermediate one.
                        boolean nextIsSamePositionAndAlsoStopped = i + 1 < path.numPoints() - 1
                                && path.getPoint(i + 1).getVelocity() < 1.0
                                && Vector.between(path.getPoint(i), path.getPoint(i + 1)).getLength() < 1e-6;
                        if (nextIsSamePositionAndAlsoStopped) {
                            continue;
                        }
                        lookaheadBarrierIndex = i;
                        KLog.d("ppDebug", () -> "calc velo accel done");
                        KLog.d("PPTest", () -> "pp calc done at " + timer.milliseconds());
                        KLog.d("PPTest", () -> "pp calc done at loop # " + loops);
                        break;
                    }
                }
            }
            return;
        }

        if (calcVelocityAccelDone && !calcTimeDone) {
            calculatePathTime(path);
        }
    }

    @Override
    public void update() {
        if (isDone) {
            return;
        }

        if (!hasStarted) {
            if (actionStartTimeMS < 0) {
                actionStartTimeMS = System.currentTimeMillis();
            }
            hasStarted = true;
            lastPosition = new Position(SharedData.getOdometryWheelIMUPosition());
            timeoutTimer.reset();
            progressIndex = 0;
        }

        if (injectDone && smootherDone && calcDistanceDone && calcVelocityAccelDone) {

            // The time estimate doesn't affect driving, so finish it here (one point per loop)
            // if the path was planned too late for it to be done before this move started.
            if (!calcTimeDone) {
                calculatePathTime(path);
            }

            // The path may have been planned from a predicted start (the previous move's end,
            // or the init pose). Before driving it, make sure the robot is actually there;
            // otherwise replan from where the robot is now.
            if (!startChecked) {
                startChecked = true;
                if (!skipStartCheck && Vector.between(new Position(SharedData.getOdometryWheelIMUPosition()),
                        injectSourcePath.getPoint(0)).getLength() > REPLAN_DISTANCE_MM) {
                    KLog.d("ppDebug", () -> getName() + " robot not at planned start, replanning");
                    planStartFrom = null;
                    planStartPosition = null;
                    skipStartCheck = true; // only replan once, the new start is stale by the time it's done
                    reset();
                    return;
                }
            }

            currentPosition = new Position(SharedData.getOdometryWheelIMUPosition());
            KLog.d("ppDebug", () -> "currentPosition: " + currentPosition);

            // Start the timeout clock on the first loop that actually drives, not the first update().
            // If the path is still being planned when the action starts, planning can take seconds,
            // and counting that would time out the move before the robot ever drives.
            if (!driveStarted) {
                driveStarted = true;
                startTimeMS = System.currentTimeMillis();
                lastMilli = 0;
                lastPosition = currentPosition;
                KLog.d("ppDebug", () -> getName() + " path ready, driving (planning took "
                        + (System.currentTimeMillis() - actionStartTimeMS) + " ms)");
            }

//            int lastIdx = path.numPoints() - 1;
//            int closestIdx = findClosestNextPointIndex(path, currentPosition);
//            KLog.d("ppDebug", () -> "closestIdx index: " + closestIdx);

            double elapsedTime = System.currentTimeMillis() - startTimeMS;

            if (elapsedTime >= maxTimeOutMS) {
                setIsDone(true);
                //Log.d("purepursaction_debug_follow", "done timeout  " + getName());
                return;
            }

            // still in ms
            double dtSeconds  = (elapsedTime - lastMilli) / 1000.0;     // convert ms → s

            // guard against a zero‐division on the very first loop:
            if (dtSeconds <= 0) dtSeconds = 1e-3;  // 1 ms

            // compute distance travelled since last loop (in mm)
            Vector lastToCurrent = Vector.between(lastPosition, currentPosition);
            double distanceMm       = lastToCurrent.getLength();

            // now velocity in mm/s
            currentVelocityMmPerS = distanceMm / dtSeconds;

            if (distanceMm < 0.1) {
                double finalDtSeconds = dtSeconds;
                KLog.d("ppDebugStuck", () -> String.format("WARNING: Robot not moving! Distance=%.3fmm in %.3fs",
                    distanceMm, finalDtSeconds));
            }

            // Under the deadband counts as 0, not "skip": skipping froze the filter at its last value
            // when the robot stopped suddenly (e.g. hit something), so slowEnough never became true.
            double deadbandedVelocityMmPerS =
                    Math.abs(currentVelocityMmPerS) > VELOCITY_DEADBAND ? currentVelocityMmPerS : 0;
            filteredVelocityMmPerS = (FILTER_SMOOTHING_FACTOR * filteredVelocityMmPerS) +
                    ((1 - FILTER_SMOOTHING_FACTOR) * deadbandedVelocityMmPerS);

            currentLookAheadRadius = LOOK_AHEAD_RADIUS_MM;

            int closestIdx = updateProgressIndex(path, currentPosition);
            int loggedClosestIdx = closestIdx; // closestIdx is reassigned below; the lambda needs an effectively final copy
            KLog.d("ppDebug", () -> "closest index " + loggedClosestIdx);

            int startSegment = Math.max(0, closestIdx - 1);

            int lastIdx = path.numPoints() - 1;

            // An in-place-rotation waypoint (same x,y as the previous point, different theta)
            // sits on a zero-length segment, which lineCircleIntersection() can never find -
            // once the robot is within lookahead range, the search jumps straight past it to
            // the segment after it. Only engage this override once we're actually close to the
            // barrier (so normal lookahead pursuit still governs the rest of the path), and force
            // the robot to fully reach and lock onto the barrier waypoint's heading before
            // letting normal pursuit resume.
            if (lookaheadBarrierIndex > 0 && !barrierSatisfied) {
                Position barrierPoint = path.getPoint(lookaheadBarrierIndex);
                double barrierDist = Vector.between(currentPosition, barrierPoint).getLength();

                if (barrierDist <= LOOK_AHEAD_RADIUS_MM) {
                    double barrierAngleError = MathFunctions.angleWrapRad(
                            barrierPoint.getTheta() - currentPosition.getTheta()
                    );
                    boolean barrierPositionReached = barrierDist < Math.max(lastSearchRadius, BARRIER_POSITION_TOLERANCE_MM);

                    boolean barrierAngleReached;
                    if (barrierPoint.isFollowAngleTight()) {
                        barrierAngleReached = Math.abs(barrierAngleError) <= Math.toRadians(tightAngleLockingThresholdDeg);
                    } else {
                        barrierAngleReached = Math.abs(barrierAngleError) <= Math.toRadians(looseAngleLockingThresholdDeg);
                    }

                    // Stall fallback: heading is right and the robot has stopped short of the barrier.
                    boolean barrierStalled = false;
                    if (barrierAngleReached && barrierDist < BARRIER_STALL_DISTANCE_MM && distanceMm < BARRIER_STALL_MOVE_MM) {
                        if (barrierStallStartMs < 0) {
                            barrierStallStartMs = elapsedTime;
                        }
                        barrierStalled = elapsedTime - barrierStallStartMs >= BARRIER_STALL_TIME_MS;
                    } else {
                        barrierStallStartMs = -1;
                    }

                    if ((barrierPositionReached || barrierStalled) && barrierAngleReached) {
                        barrierSatisfied = true;
                        if (barrierStalled && !barrierPositionReached) {
                            KLog.d("ppDebug", () -> String.format("barrier stalled %.1fmm away, accepting it", barrierDist));
                        }
                        // The point before an in-place turn sits at the same (x,y) with ~0 velocity,
                        // and updateProgressIndex() can't pick the barrier over it (equal distance),
                        // so progress would stay there and the robot would get 0 drive velocity.
                        // Move progress onto the barrier so targetPosition() steps past it.
                        progressIndex = Math.max(progressIndex, lookaheadBarrierIndex);
                        closestIdx = progressIndex;
                        KLog.d("ppDebug", () -> "barrier waypoint satisfied at index " + lookaheadBarrierIndex);
                    } else {
                        KLog.d("ppDebugFollow", () -> String.format(
                                "Driving to barrier waypoint: dist=%.1fmm angleErr=%.1f°",
                                barrierDist, Math.toDegrees(barrierAngleError)));
                        targetPosition(barrierPoint, currentPosition, closestIdx);
                        lastMilli = elapsedTime;
                        lastPosition = currentPosition;
                        return;
                    }
                }
            }

            double dError = Vector.between(currentPosition, path.getLastPoint()).getLength();

            double aError = MathFunctions.angleWrapRad(
                    path.getLastPoint().getTheta() - currentPosition.getTheta()
            );

            // Position/angle proximity to the last point alone is vacuous for a path whose end
            // coincides with (or is near) its start - e.g. an out-and-back path - since that's
            // trivially true before the robot has moved at all. Require actual progress along
            // the path (closestIdx near lastIdx) too.
            boolean hasReachedEndOfPath = closestIdx >= lastIdx - 1;
            KLog.d("ppDebug", () -> "has reached end of path " + hasReachedEndOfPath);

            boolean atFinalPosition = dError < lastSearchRadius;
            KLog.e("ppDebug", () -> "at final position " + atFinalPosition);

            boolean atFinalAngle =
                    Math.abs(aError) <= Math.toRadians(finalAngleLockingThreshholdDeg);
            KLog.e("ppDebug", () -> "at final angle " + atFinalAngle);


            boolean slowEnough = Math.abs(filteredVelocityMmPerS) < FINISH_MAX_VELOCITY_MM_PER_S;
            if (hasReachedEndOfPath && atFinalPosition && atFinalAngle && slowEnough) {
                finishedMoving();
                return;
            }

            follow = path.searchFrom(currentPosition, currentLookAheadRadius, startSegment);

            // Reject a follow point that is behind the current direction of travel.
            // This prevents the lookahead circle from jumping across a U-turn waypoint
            // and finding a return-leg point while the robot is still on the forward leg.
            if (follow.isPresent() && closestIdx < path.numSegments()) {
                Vector pathDir = path.getSegment(Math.min(closestIdx, path.numSegments() - 1)).getVector();
                Vector toFollow = Vector.between(currentPosition, follow.get());
                if (pathDir.dot(toFollow) < 0) {
                    // Fall back to the next path point ahead so the robot keeps moving forward.
                    int nextIdx = Math.min(closestIdx + 1, path.numPoints() - 1);
                    follow = Optional.of(path.getPoint(nextIdx));
                }
            }

            KLog.d("ppDebugFollow", () -> String.format("Lookahead: radius=%.1f, found=%s, prevFollow=%s",
                currentLookAheadRadius,
                follow.isPresent() ? "YES" : "NO",
                prevFollow.isPresent() ? prevFollow.get().getPoint() : "NONE"));

            // Check for the final point
            // If lookAhead finds a point AND that point is the last point,
            // it means we should shrink our search radius for the next iteration.
            // This is a more robust way to handle the end of the path.
            if (follow.isPresent() && Vector.between(follow.get(), path.getLastPoint()).getLength() < 1e-6) {
                KLog.d("ppDebugFollow", () -> "Follow point is last point, shrinking radius");
                currentLookAheadRadius = LAST_RADIUS_MM;
                follow = path.searchFrom(currentPosition, currentLookAheadRadius, startSegment);
                KLog.d("ppDebugFollow", () -> String.format("After shrink: radius=%.1f, found=%s",
                    currentLookAheadRadius, follow.isPresent() ? "YES" : "NO"));
            }

            if (follow.isPresent()) {
//                int followIndex = path.getIndex(follow.get());
//                int lastIndex = path.numPoints() - 1;
//
//                KLog.d("ppDebugFollow", () -> String.format("Following point %d/%d: (%.1f, %.1f, %.1f°)",
//                    followIndex, lastIndex,
//                    follow.get().getX(), follow.get().getY(), Math.toDegrees(follow.get().getTheta())));

                // We have a point to follow
                targetPosition(follow.get(), currentPosition, closestIdx);

            } else {
                // No lookahead found. If we're still approaching a U-turn barrier,
                // drive to the barrier waypoint so the robot stops there before reversing.
                boolean barrierActive = lookaheadBarrierIndex > 0
                        && progressIndex < lookaheadBarrierIndex
                        && Vector.between(currentPosition, path.getPoint(lookaheadBarrierIndex)).getLength() >= lastSearchRadius;

                if (barrierActive) {
                    KLog.d("ppDebugFollow", () -> "Driving to barrier waypoint");
                    targetPosition(path.getPoint(lookaheadBarrierIndex), currentPosition, closestIdx);
                } else {
                    double angleError = MathFunctions.angleWrapRad(
                            path.getLastPoint().getTheta() - currentPosition.getTheta()
                    );

                    Vector between = Vector.between(currentPosition, path.getLastPoint());
                    double distanceToEnd = between.getLength();

                    KLog.d("ppDebugFollow", () -> String.format("NO LOOKAHEAD! Final lock: angleErr=%.1f° (thresh=%.1f°), dist=%.1fmm (thresh=%.1fmm)",
                        Math.toDegrees(angleError), finalAngleLockingThreshholdDeg,
                        distanceToEnd, lastSearchRadius));

                    if (Math.abs(angleError) <= Math.toRadians(finalAngleLockingThreshholdDeg) &&
                            distanceToEnd < lastSearchRadius
                            && Math.abs(filteredVelocityMmPerS) < FINISH_MAX_VELOCITY_MM_PER_S) {
                        KLog.d("ppDebugFollow", () -> "FINISHING MOVEMENT - within thresholds");
                        finishedMoving();
                    } else {
                        KLog.d("ppDebugFollow", () -> "Driving to final point");
                        targetPosition(path.getLastPoint(), currentPosition, closestIdx);
                    }
                }
            }


//            xVelocity = (Math.abs(lastPosition.getX() - currentPosition.getX())) / (Math.abs(lastMilli - timeoutTimer.milliseconds()));
//            yVelocity = (Math.abs(lastPosition.getY() - currentPosition.getY())) / (Math.abs(lastMilli - timeoutTimer.milliseconds()));
//            thetaVelocity = (Math.abs(lastPosition.getTheta() - currentPosition.getTheta())) / (Math.abs(lastMilli - timeoutTimer.milliseconds()));

//            if(xVelocity < 0.001 && yVelocity < 0.001 && thetaVelocity < 0.001) {
//                if(timeoutTimer.milliseconds() > 5000) {
//                    Log.d("ppDebug", "finish by velocity");
//                    finishedMoving();
//                }
//            } else {
//                timeoutTimer.reset();
//            }

            lastMilli = elapsedTime;
            lastPosition = currentPosition;
        } else {
            // Wait for points (e.g. after replan() but before addPoint()) before precomputing.
            if (!getPathPoints().isEmpty()) {
                long deadline = System.nanoTime() + 3_000_000; // 3 ms budget
                while (!isPrecomputeDone() && System.nanoTime() < deadline) {
                    precomputeWhileBlocked(); // same step function, unchanged
                } //finish precompute
            }
        }

    }

    public void finishedMoving() {
        driveTrain.setPower(0);

        checkDoneCounter++;
        KLog.d("ppDebug", () -> "checking done " + checkDoneCounter);

        //Log.d("purepursaction_debug_checkDone", "checkDoneCounter: " + checkDoneCounter + "name:" +  name);

        if (checkDoneCounter >= maxCheckDoneCounter) {
            //Log.d("purepursaction_debug_checkDone",
            //"Done" + checkDoneCounter + "name:" +  name + "Pos: " + currentPosition);
            isDone = true;
            KLog.d("ppDebug", () -> "pp done");
            KLog.d("ppDebug", () -> "current position: " + currentPosition.toCompactString());
            KLog.d("ActionTime", () -> this.getName() + " done in " + actionTimer.milliseconds() + " ms");
            KLog.d("PurePursuitTime", () -> "Finished at: " + timer.milliseconds());
        }
    }

    /**
     * Estimated time to drive this action's path, in milliseconds. Built up one point per
     * precompute step (see calculatePathTime), so this is free to call every loop.
     * Returns -1 until the estimate is finished.
     */
    public double getEstimatedPathTimeMS() {
        return estimatedPathTimeMS;
    }

    /**
     * Adds one segment's time to the path time estimate per call (like calculateDistanceAlongPath).
     * Runs after the velocity profile, going forward: the profile only limits deceleration
     * (it starts at 0 and jumps straight to cruise speed), so each point's speed is also capped
     * by how fast the robot can accelerate to it from the point before. Each segment takes
     * the slowest of: driving at the profiled speed, turning at max angular velocity, or the
     * wheels' combined drive + turn travel at max wheel velocity.
     * Ignores the final settle/angle-lock time, so the real run will be slightly longer.
     */
    private void calculatePathTime(Path path) {
        if (calcTimeIndex == 0) {
            calcTimePrevVelocity = 0;  // robot starts at rest
            calcTimeTotalSec = 0;
            calcTimeIndex = 1;
        }

        if (calcTimeIndex <= path.numPoints() - 1) {
            Position prev = path.getPoint(calcTimeIndex - 1);
            Position curr = path.getPoint(calcTimeIndex);
            double distance = prev.distanceTo(curr);

            double reachableVelocity = Math.sqrt(calcTimePrevVelocity * calcTimePrevVelocity + 2 * MAX_ACCELERATION * distance);
            double velocity = Math.min(curr.getVelocity(), reachableVelocity);

            double avgVelocity = (calcTimePrevVelocity + velocity) / 2;
            double driveTimeSec = avgVelocity > 1e-6 ? distance / avgVelocity : 0;
            double turnAngle = Math.abs(MathFunctions.angleWrapRad(curr.getTheta() - prev.getTheta()));
            double turnTimeSec = turnAngle / MAX_ANGULAR_VELOCITY;

            // Driving and turning share wheel speed (wheel = vx + vy + omega, clipped per wheel),
            // so together they're slower than either alone. Wheel travel for the segment is
            // |x_r| + |y_r| (robot frame, so diagonals cost more) plus the rotation's arc.
            double dx = curr.getX() - prev.getX();
            double dy = curr.getY() - prev.getY();
            double heading = prev.getTheta();
            double x_r =  Math.cos(heading) * dx + Math.sin(heading) * dy;
            double y_r = -Math.sin(heading) * dx + Math.cos(heading) * dy;
            double wheelTravel = Math.abs(x_r) + Math.abs(y_r) + K_OMEGA * turnAngle;
            double wheelLimitedTimeSec = wheelTravel / MAX_WHEEL_VELOCITY;

            calcTimeTotalSec += Math.max(Math.max(driveTimeSec, turnTimeSec), wheelLimitedTimeSec);
            calcTimePrevVelocity = velocity;
            calcTimeIndex++;
        } else {
            estimatedPathTimeMS = calcTimeTotalSec * 1000;
            calcTimeDone = true;
            KLog.d("ppDebug", () -> "estimated path time " + estimatedPathTimeMS + " ms");
        }
    }

    public Optional<Position> getCurrentFollowPoint() {
        return follow;
    }

    public Path getPath() {
        return path;
    }

    public Optional<Position> getClosestPathPoint() {
        if (path == null || !calcVelocityAccelDone) {
            return Optional.empty();
        }
        Position current = new Position(SharedData.getOdometryWheelIMUPosition());
        int closestIdx = updateProgressIndex(path, current);
        return Optional.of(path.getPoint(closestIdx));
    }


    private void injectPoints() {
//        int spacingMM = 100;

        if (injectSourcePath == null) {
            // Inject along the robot -> first waypoint leg too, not just between waypoints.
            // Otherwise a single-waypoint path is just [robotStart, waypoint], both with
            // profile velocity 0, so the robot only rotates and never translates.
            // If the previous move hasn't finished yet, plan from where it will end (known ahead of
            // time, so this path can be precomputed during init). Otherwise the robot's live
            // position is the best start.
            Position robotStart = planStartPosition != null
                    ? new Position(planStartPosition)
                    : (planStartFrom != null && !planStartFrom.getIsDone() && !planStartFrom.getPathPoints().isEmpty())
                    ? new Position(planStartFrom.getPathPoints().get(planStartFrom.getLastPointIndex()))
                    : new Position(SharedData.getOdometryWheelIMUPosition());
            List<Position> sourcePoints = new ArrayList<>(pathPoints);
            if (!sourcePoints.isEmpty() && Vector.between(robotStart, sourcePoints.get(0)).getLength() <= 1e-6) {
                sourcePoints.remove(0);
            }
            sourcePoints.add(0, robotStart);
            injectSourcePath = new Path(sourcePoints);

            injectedPathPoints.add(robotStart);
            pointInject = 1;
        }

        Path path = injectSourcePath;

        if (segInject < path.numSegments()) {
            Vector vector = path.getSegment(segInject).getVector();
            double segmentLength = vector.getLength();
//            double eps = 1e-6;
//            double numPointsFit = (int) Math.floor((segmentLength - eps) / spacingMM);
//            //Log.d("ppDebug", "num points fit: " + numPointsFit);
//
//            if (Math.abs(numPointsFit * spacingMM - segmentLength) < 1e-6) {
//                numPointsFit--;
//            }

            if (segmentLength < 1e-6) {
                Position end = path.getSegment(segInject).getFinish();
                injectedPathPoints.add(end);
                segInject++;
                injectDistance = 0;
                return;
            }

            Vector norm = vector.normalize();
//            Vector unitVector = new Vector(norm.getX() * spacingMM, norm.getY() * spacingMM);

            Position start = path.getSegment(segInject).getStart();
            Position end = path.getSegment(segInject).getFinish();

            double startTheta = start.getTheta();
            double endTheta = end.getTheta();

            double nextSpacing = getSpacingForDistance(injectDistance, segmentLength, segInject, path.numSegments());
            double nextDistance = injectDistance + nextSpacing;

//            int i = pointInject + ((segInject == 0) ? 1 : 0);

            if (nextDistance < segmentLength - 1e-6) {
                double x = start.getX() + norm.getX() * nextDistance;
                double y = start.getY() + norm.getY() * nextDistance;

//                double t = pointInject / numPointsFit;
//                double theta = MathFunctions.interpolateAngle(startTheta, endTheta, t);

                double thetaT = nextDistance / segmentLength;
                thetaT = Math.max(0.0, Math.min(1.0, thetaT));
                double theta = MathFunctions.interpolateAngle(startTheta, endTheta, thetaT);

//                double theta;
//                if (MAX_ANGULAR_VELOCITY * pointInject > endTheta) {
//                    theta = endTheta;
//                } else {
//                    theta = MAX_ANGULAR_VELOCITY * pointInject;
//                }

                injectedPathPoints.add(new Position(x, y, theta));
                KLog.d("ppDebug", () -> this.getName() + " injected point: " + x + ", " + y + ", " + theta);

                injectDistance = nextDistance;
            } else {
                injectedPathPoints.add(end);
                KLog.d("ppDebug", () -> this.getName() + " segment endpoint: " + end.getX() + ", " + end.getY() + ", " + end.getTheta());

                injectDistance = 0;
                segInject++;
            }

        } else {
            injectDone = true;

            KLog.d("ppDebug", () -> "injection fin");


//            Position finalOriginalPoint = path.getLastPoint();
//            Position lastInjectedPoint = injectedPathPoints.get(injectedPathPoints.size() - 1);
//
//            // If the last injected point is NOT the same as the final original point,
//            // then we need to add the final original point.
//            final double EPSILON = 1e-6;
//            if (Math.abs(lastInjectedPoint.getX() - finalOriginalPoint.getX()) > EPSILON ||
//                    Math.abs(lastInjectedPoint.getY() - finalOriginalPoint.getY()) > EPSILON) {
//
//                injectedPathPoints.add(finalOriginalPoint);
//            }
//
//            injectedPathPoints.add(path.getLastPoint());
//
//            KLog.d("ppDebug", () -> "injected last point: " + path.getLastPoint().getX() + ", " + path.getLastPoint().getY() + ", " + path.getLastPoint().getTheta());

        }
    }

    private double getSpacingForDistance(double distanceAlongSegment, double segmentLength, int segInject, int totalSegments) {
        double smallSpacing = 50.0;
        double largeSpacing = 125.0;

        double distToEnd = segmentLength - distanceAlongSegment;

        if ((!(segInject == 0) && distanceAlongSegment < 2 * smallSpacing) || (distToEnd <= largeSpacing + 2 * smallSpacing)) {
            return smallSpacing;
        }

        return largeSpacing;
    }

    private void smoother(Path path) {

        if (newPath == null && injectDone) {
            // Copy the points: if newPath shared Position objects with path, smoothing would move
            // the "original" points too, so nothing anchors the path and it never converges.
            newPath = new Path(path.getPath().stream().map(p -> {
                Position copy = new Position(p);
                copy.setFollowAngleTight(p.isFollowAngleTight());
                return copy;
            }).collect(Collectors.toList()));
        }

        // No interior points to smooth (indices 1..numPoints-2 don't exist)
        if (path.numPoints() < 3) {
            smootherDone = true;
            return;
        }

        if (path.numPoints() < 5) {
            smootherDone = true;
            return;
        }

        smootherLoops++;

        // Scale the stop threshold with the number of smoothed points: done once the points are
        // moving less than SMOOTHER_PER_POINT_TOLERANCE mm each (on average) in a full pass.
        double tolerance = SMOOTHER_PER_POINT_TOLERANCE * (path.numPoints() - 2);

        if (injectDone && (!finishedCurrentLoop || change >= tolerance)) {

            if (finishedCurrentLoop && change >= tolerance) {
                smootherI = 1; //skip 0 don't smooth first point
                change = 0.0;
                finishedCurrentLoop = false;
            }

            if (smootherI < path.numPoints()-1) { //skip last point

                // Add a check to skip original waypoints, small tolerance for floating-point comparison
                boolean isOriginal = false;
                for (Position original : pathPoints) {
                    if (Math.abs(path.getPoint(smootherI).getX() - original.getX()) < 1e-6 &&
                            Math.abs(path.getPoint(smootherI).getY() - original.getY()) < 1e-6) {
                        isOriginal = true;
                        break;
                    }
                }

                if (isOriginal) {
                    // Skip smoothing this point
                    smootherJ = 0;
                    smootherI++;
                    return;
                }

                Vector cornerBias = getCornerBias(path, smootherI);
                double cornerWeight = getCornerWeight(path, smootherI);
                double localA = getOriginalPullWeight(path, smootherI);
                double localB = getNeighborPullWeight(path, smootherI);

                // x and y updates are independent (weights come from the immutable path), so do
                // both for this point in one call and advance, instead of 3 calls per point.
                double auxX = newPath.getPoint(smootherI).getX();
                newPath.getPoint(smootherI).addX(localA * (path.getPoint(smootherI).getX() - newPath.getPoint(smootherI).getX())
                        + localB * (newPath.getPoint(smootherI-1).getX() + newPath.getPoint(smootherI+1).getX() - (2.0 * newPath.getPoint(smootherI).getX()))
                + SMOOTHER_CORNER_PULL * cornerWeight * cornerBias.getX());
                change += Math.abs(auxX - newPath.getPoint(smootherI).getX());

                double auxY = newPath.getPoint(smootherI).getY();
                newPath.getPoint(smootherI).addY(localA * (path.getPoint(smootherI).getY() - newPath.getPoint(smootherI).getY())
                        + localB * (newPath.getPoint(smootherI-1).getY() + newPath.getPoint(smootherI+1).getY() - (2.0 * newPath.getPoint(smootherI).getY()))
                + SMOOTHER_CORNER_PULL * cornerWeight * cornerBias.getY());
                change += Math.abs(auxY - newPath.getPoint(smootherI).getY());

                smootherJ = 0;
                smootherI++;
            }

            if (smootherI == path.numPoints()-1) {
                finishedCurrentLoop = true;
                smootherPasses++;
                int pass = smootherPasses;
                double passChange = change;
                int smoothedPoints = path.numPoints() - 2;
                KLog.d("PPTest", () -> String.format("smoother pass %d: change=%.2f mm total, %.3f mm/point (stop below %.2f)",
                        pass, passChange, passChange / smoothedPoints, tolerance));
            }

        } else {
            KLog.d("PPTest", () -> "smoother loops" + smootherLoops);
            smootherDone = true;
        }
    }

    private double getOriginalPullWeight(Path path, int pointIndex) {
        if (pointIndex + 1 < path.numPoints()) {
            if (getOriginalWaypointIndex(path.getPoint(pointIndex + 1)) != -1) {
                return 0.2; // 0.025
            }
        }
        if (pointIndex - 1 >= 0) {
            if (getOriginalWaypointIndex(path.getPoint(pointIndex - 1)) != -1) {
                return 0.2; // 0.025
            }
        }

        if (pointIndex + 2 < path.numPoints()) {
            if (getOriginalWaypointIndex(path.getPoint(pointIndex + 2)) != -1) {
                return 0.3; // 0.05
            }
        }
        if (pointIndex - 2 >= 0) {
            if (getOriginalWaypointIndex(path.getPoint(pointIndex - 2)) != -1) {
                return 0.3; // 0.05
            }
        }

        return SMOOTHER_A;
    }

    private double getNeighborPullWeight(Path path, int pointIndex) {
        if (pointIndex + 1 < path.numPoints()) {
            if (getOriginalWaypointIndex(path.getPoint(pointIndex + 1)) != -1) {
                return 0.4; // 0.2
            }
        }
        if (pointIndex - 1 >= 0) {
            if (getOriginalWaypointIndex(path.getPoint(pointIndex - 1)) != -1) {
                return 0.4; // 0.2
            }
        }

        if (pointIndex + 2 < path.numPoints()) {
            if (getOriginalWaypointIndex(path.getPoint(pointIndex + 2)) != -1) {
                return 0.5; // 0.3
            }
        }
        if (pointIndex - 2 >= 0) {
            if (getOriginalWaypointIndex(path.getPoint(pointIndex - 2)) != -1) {
                return 0.5; // 0.3
            }
        }

        return SMOOTHER_B;
    }

    private int getOriginalWaypointIndex(Position p) {
        for (int i = 0; i < pathPoints.size(); i++) {
            Position original = pathPoints.get(i);
            if (Math.abs(p.getX() - original.getX()) < 1e-6 &&
                    Math.abs(p.getY() - original.getY()) < 1e-6) {
                return i;
            }
        }
        return -1;
    }

    private Vector getCornerBias(Path path, int pointIndex) {
        final double EPS = 1e-6;

        int originalIdx = -1;

        // find which waypoint the corner is
        if (pointIndex + 1 < path.numPoints()) {
            originalIdx = getOriginalWaypointIndex(path.getPoint(pointIndex + 1));
        }
        if (originalIdx == -1 && pointIndex - 1 >= 0) {
            originalIdx = getOriginalWaypointIndex(path.getPoint(pointIndex - 1));
        }

        // must be an actual corner, not start or end
        if (originalIdx <= 0 || originalIdx >= pathPoints.size() - 1) {
            return new Vector(0, 0);
        }

        Position fixedPrev = pathPoints.get(originalIdx - 1);
        Position fixed = pathPoints.get(originalIdx);
        Position fixedNext = pathPoints.get(originalIdx + 1);

        Vector in = Vector.between(fixedPrev, fixed).normalize();
        Vector out = Vector.between(fixed, fixedNext).normalize();

        // cross product, if >0 left turn, <0 right turn, =0 straight line
        double cross = in.getX() * out.getY() - in.getY() * out.getX();

        Vector outwardIn;
        Vector outwardOut;

        if (cross > 0) { // left turn
            outwardIn = new Vector(in.getY(), -in.getX()); // right normal vector (vector 90deg right)
            outwardOut = new Vector(out.getY(), -out.getX()); // right normal vector (vector 90deg right)
        } else if (cross < 0) { // right turn
            outwardIn = new Vector(-in.getY(), in.getX()); // left normal vector (vector 90 left)
            outwardOut = new Vector(-out.getY(), out.getX()); // left normal vector (vector 90 left)
        } else {
            return new Vector(0, 0); // straight line
        }

        double bx = outwardIn.getX() + outwardOut.getX();
        double by = outwardIn.getY() + outwardOut.getY();

        double mag = Math.sqrt(bx * bx + by * by);
        if (mag < EPS) { // if vector is extremely small it's basically 0
            return new Vector(0, 0);
        }

        return new Vector(bx / mag, by / mag); // unit vector that bisects the corner but points outward
    }

    private double getCornerWeight(Path path, int pointIndex) {
        if (pointIndex + 1 < path.numPoints()) {
            if (getOriginalWaypointIndex(path.getPoint(pointIndex + 1)) != -1) {
                return 1.0;
            }
        }
        if (pointIndex - 1 >= 0) {
            if (getOriginalWaypointIndex(path.getPoint(pointIndex - 1)) != -1) {
                return 1.0;
            }
        }

        if (pointIndex + 2 < path.numPoints()) {
            if (getOriginalWaypointIndex(path.getPoint(pointIndex + 2)) != -1) {
                return 0.5;
            }
        }
        if (pointIndex - 2 >= 0) {
            if (getOriginalWaypointIndex(path.getPoint(pointIndex - 2)) != -1) {
                return 0.5;
            }
        }

        return 0.0;
    }

    private void calculateDistanceAlongPath(Path path) {
        if (calcDistanceIndex <= path.numPoints()-1) {
            if (calcDistanceIndex == 0) {
                path.getPoint(calcDistanceIndex).setDistanceAlongPath(0);
            } else {
                Vector vector = Vector.between(path.getPoint(calcDistanceIndex - 1), path.getPoint(calcDistanceIndex));
                path.getPoint(calcDistanceIndex).setDistanceAlongPath(path.getPoint(calcDistanceIndex - 1).getDistanceAlongPath() + vector.getLength());

                KLog.d("ppDebug", () -> "set distance of point " + calcDistanceIndex + " to: " + (path.getPoint(calcDistanceIndex - 1).getDistanceAlongPath() + vector.getLength()));
            }

            calcDistanceIndex++;
        } else {
            calcDistanceDone = true;
        }
    }

    private void calculateVelocityAcceleration(Path path) {
        if (calcVAIndex < 0 && !calcVelocityAccelDone) {
            path.getPoint(path.numPoints() - 1).setCurvature(curvature(path, path.numPoints() - 1));
            path.getPoint(path.numPoints() - 1).setVelocity(0);
            path.getPoint(path.numPoints() - 1).setAcceleration(0);

            // Step 2: Set the loop index to start from the second-to-last point
            calcVAIndex = path.numPoints() - 2;
            KLog.d("adaptive pure pursuit velocity", () -> "set calcpoint to last point: " + calcVAIndex);
        }

        if (calcVAIndex >=0) {
            if (calcVAIndex == 0) {
                path.getPoint(calcVAIndex).setCurvature(curvature(path, calcVAIndex));
                path.getPoint(calcVAIndex).setVelocity(0);
//                path.getPoint(0).setAcceleration(0);
                calcVelocityAccelDone = true;
            } else {
                path.getPoint(calcVAIndex).setCurvature(curvature(path, calcVAIndex));

                path.getPoint(calcVAIndex).setVelocity(getTargetVelocity(path, calcVAIndex));
                KLog.d("ppDebug", () -> "set velocity of point " + calcVAIndex + " to " + path.getPoint(calcVAIndex).getVelocity());
                path.getPoint(0).setAcceleration(0);

                double vPrev = path.getPoint(calcVAIndex -1).getVelocity();        // mm/s
                double sPrev = path.getPoint(calcVAIndex -1).getDistanceAlongPath(); // mm
                double vCurr = path.getPoint(calcVAIndex).getVelocity();          // mm/s
                double sCurr = path.getPoint(calcVAIndex).getDistanceAlongPath(); // mm

                KLog.d("ppDebug", () -> "set acceleration of point " + calcVAIndex + " using vPrev: " + vPrev + ", sPrev: " + sPrev+ ", vCurr: " + vCurr+ ", sCurr: " + sCurr);

                double deltaS = sCurr - sPrev;                          // mm
                // avoid divide‑by‑zero for back‑to‑back identical points
                double accelMmPerS2;
                if (Math.abs(deltaS) < 1e-6) {  // if points are essentially the same
                    accelMmPerS2 = 0;  // no acceleration needed
                } else {
                    accelMmPerS2 = (vCurr*vCurr - vPrev*vPrev) / (2.0 * deltaS);
                }
                // Clamp acceleration to reasonable bounds
                accelMmPerS2 = Math.max(-MAX_ACCELERATION, Math.min(MAX_ACCELERATION, accelMmPerS2));
                path.getPoint(calcVAIndex).setAcceleration(accelMmPerS2);
                double finalAccelMmPerS = accelMmPerS2;
                KLog.d("ppDebug", () -> "set acceleration of point " + calcVAIndex + " to: " + finalAccelMmPerS);

            }

            KLog.d("adaptive pure pursuit velocity", () -> "calculated point: " + calcVAIndex);
            calcVAIndex--;

        } else {
            calcVelocityAccelDone = true;
        }
    }

    public static double curvature(Path path, int positionIndex) {

        // Ensure that positionIndex allows for accessing points before and after
        if (positionIndex <= 0 || positionIndex >= path.numPoints() - 1) {
            return 0.0;
        }

        Position p1 = path.getPoint(positionIndex - 1);
        Position p2 = path.getPoint(positionIndex);
        Position p3 = path.getPoint(positionIndex + 1);

        double x1 = p1.getX();
        double y1 = p1.getY();
        double x2 = p2.getX();
        double y2 = p2.getY();
        double x3 = p3.getX();
        double y3 = p3.getY();

        // Calculate the signed area (twice the area of the triangle formed by the three points)
        // This is a robust way to check for collinearity and determine the sign of curvature.
        double area2 = (x2 - x1) * (y3 - y1) - (x3 - x1) * (y2 - y1);

        // Check for collinearity (points lie on a straight line)
        // Use a small epsilon for floating point comparison
        final double EPSILON = 1e-9; // A very small number to account for floating-point inaccuracies
        if (Math.abs(area2) < EPSILON) {
            // Collinear — check if the path reverses direction (U-turn on a straight line).
            // The three-point formula gives 0 curvature here, which would assign full speed at
            // the turning point. If the incoming and outgoing vectors point opposite directions
            // (negative dot product), return a very large curvature to force velocity → 0.
            double inX = x2 - x1, inY = y2 - y1;
            double outX = x3 - x2, outY = y3 - y2;

            // p1 and p2 sit at the same (x,y): this waypoint is a pure in-place rotation
            // (heading change with zero displacement), e.g. addPoint(x,y,90) followed by
            // addPoint(x,y,180). The reversal check below can't see this case since the
            // incoming vector is (0,0), so its dot product with anything is always 0, never
            // negative. Force a hard stop here too so the robot fully turns in place instead
            // of gliding through at full speed.
            if (inX * inX + inY * inY < EPSILON) {
                if (Math.abs(MathFunctions.angleWrapRad(p2.getTheta() - p1.getTheta())) > 1e-6) {
                    return 1e6;
                }
                return 0.0;
            }

            if (inX * outX + inY * outY < 0) {
                return 1e6;
            }
            return 0.0;
        }

        // Calculate the lengths of the sides of the triangle
        double a = Math.sqrt(MathFunctions.square(x1 - x2) + MathFunctions.square(y1 - y2)); // Distance p1 to p2
        double b = Math.sqrt(MathFunctions.square(x2 - x3) + MathFunctions.square(y2 - y3)); // Distance p2 to p3
        double c = Math.sqrt(MathFunctions.square(x3 - x1) + MathFunctions.square(y3 - y1)); // Distance p1 to p3

        // Calculate the radius of the circumcircle of the triangle formed by p1, p2, p3
        double radius = (a * b * c) / (2 * Math.abs(area2)); // Use Math.abs(area2) since radius is always positive

        // If radius is extremely large (effectively infinite), curvature is 0
        if (radius > 1e9) { // Arbitrarily large number, adjust as needed
            return 0.0;
        }

        // Curvature is 1/R. The sign of the curvature indicates the direction of the curve.
        // A positive curvature can indicate a turn to the left, and negative to the right, depending on your coordinate system and how "area2" is interpreted.
        // For pure pursuit, often the magnitude is used for speed, and steering is determined by the look-ahead point's position relative to the robot's heading.
        // However, if you want signed curvature, you can divide area2 by the radius components.
        // For general usage in path following, a simple 1/R is often sufficient, with the controller deciding the turn direction. If the original intent was signed curvature:
        return Math.signum(area2)/radius;

    }

    private double calculateVelocity(Path path, int positionIndex) {
        if (positionIndex <= 0) {
            return 0;                // don’t drive “backwards” into start
        } else if (positionIndex == path.numPoints()-1) {
            return 0;
        }

        double curvature = Math.abs(curvature(path, positionIndex));
        if (curvature < 1e-6) return PATH_MAX_VELOCITY; // straight line

        double mag = Math.min(PATH_MAX_VELOCITY, K / Math.abs(curvature(path, positionIndex)));

        return mag;
    }

    private double getTargetVelocity(Path path, int positionIndex) {
        // v_next is the velocity of the next point in the path, which is what we need to decelerate to.
        double v_next = path.getPoint(positionIndex + 1).getVelocity();

        double d = path.getPoint(positionIndex + 1).getDistanceAlongPath() - path.getPoint(positionIndex).getDistanceAlongPath();

        // calculate max velocity (v_f) at the current point to be able to decelerate to v_next over the distance d
        double v_f = Math.sqrt(MathFunctions.square(v_next) + (2 * MAX_ACCELERATION_FINAL * d));

        KLog.d("ppDebug", () -> "velocity of " + positionIndex + " set to " + (Math.min(v_f, calculateVelocity(path, positionIndex)) == v_f ? "v_f" : "calculated vel"));
        //robot velocity at the current point is the minimum of max velocity allowed by the path's curvature, and max velocity allowed by deceleration to the next point.
        return Math.min(v_f, calculateVelocity(path, positionIndex));
    }

    // Weight for arc-length penalty in findClosestNextPointIndex. Higher values make the
    // search prefer points that are closer along the path over points that are closer in
    // Euclidean distance, preventing jumps to the return leg of U-turns.
    private static final double CLOSEST_POINT_LAMBDA = 1.0;

//    private int findClosestNextPointIndex(Path path, Position current) {
//        KLog.d("closest", () ->
//                "ENTER lastClosestIndex=" + lastClosestIndex);
//
//        int bestIndex = lastClosestIndex;
//        double bestDist = dist(path.getPoint(bestIndex), current);
//
//        // Large window so U-turns (many points ahead but physically nearby) are visible,
//        // while the arc-length penalty prevents jumping to the wrong leg.
//        int searchWindow = 10;
//
//        int end = Math.min(path.numPoints() - 1, lastClosestIndex + searchWindow);
//
//        for (int i = lastClosestIndex + 1; i <= end; i++) {
//            double d = dist(path.getPoint(i), current);
//
//            if (d < bestDist) {
//                bestDist = d;
//                bestIndex = i;
//            }
//        }
//
//        if (bestIndex != lastClosestIndex) {
//            int finalBestIndex = bestIndex;
//            KLog.d("closest", () ->
//                    "Closest changed " + lastClosestIndex + " -> " + finalBestIndex);
//        }
//
//        lastClosestIndex = bestIndex;
//
//        KLog.d("closest", () ->
//                "EXIT bestIndex=" + lastClosestIndex);
//
//
//        return bestIndex;
//    }

    private int updateProgressIndex(Path path, Position robot) {

        int best = progressIndex;
        double bestDist = Vector.between(robot, path.getPoint(progressIndex)).getLength();

        // Only look a few points ahead
        int end = Math.min(progressIndex + 5, path.numPoints() - 1);

        for (int i = progressIndex + 1; i <= end; i++) {
            double d = Vector.between(robot, path.getPoint(i)).getLength();

            if (d < bestDist) {
                bestDist = d;
                best = i;
            }
        }

        if (best != progressIndex) {
            int finalBest = best;
            KLog.d("progress", () ->
                    progressIndex + " -> " + finalBest);
        }

        progressIndex = best;
        return progressIndex;
    }

    private double calculateMotorOutput(double wheelVelocity, double acceleration) {
        // Give filteredVelocityMmPerS the same sign as wheelVelocity so the K_p error
        // reflects speed difference rather than doubling when direction is reversed.
        double signedFiltered = Math.copySign(filteredVelocityMmPerS, wheelVelocity);
        return (K_p * (wheelVelocity - signedFiltered) + K_v * wheelVelocity + K_a * Math.signum(wheelVelocity) * acceleration);
    }

    public boolean isWithinDistancePoint(int index, double distanceThreshold) {
        if (path == null || !calcVelocityAccelDone) {
            return false;
        }
        if (index < 0 || index >= pathPoints.size()) {
            return false;
        }

        if (updateProgressIndex(path, currentPosition) == index) {
            double distanceToPoint = pathPoints.get(index).distanceTo(currentPosition);
            if ((distanceToPoint < distanceThreshold)) {
                KLog.d("PurePursuitAction_WithinDistancePoint", () ->
                        "distanceToPoint: " + distanceToPoint +
                                " targetPosition " + path.getPoint(index));
                return true;
            }
        }
        return false;
    }


    /**
     * Plan this path starting from the last point of previousMove instead of the robot's live
     * position, so it can be precomputed during init. Defaults to the adaptive move constructed
     * just before this one; pass null to always plan from the robot's live position. If the robot
     * turns out to be more than REPLAN_DISTANCE_MM from that point when this path is about to be
     * driven, it replans from where it is.
     */
    /**
     * Discards the current path (even mid-follow) so new points can be added with addPoint() and
     * planned/followed from the robot's live position. Does not touch the motors, so the robot
     * keeps its last commanded power while the new path precomputes. Call addPoint() for the new
     * path in the same loop iteration.
     */
    public void replan() {
        clearPoints();
        planStartFrom = null;   // plan from the live position, not a previous action's end
        planStartPosition = null;
        skipStartCheck = true;  // the start is stale by the time precompute finishes; don't replan again
        reset();
    }

    public void setPlanStartFrom(IPurePursuitAction previousMove) {
        this.planStartFrom = previousMove;
    }

    /**
     * Plan this path from a known position instead of the previous adaptive move's end. Use it when something that
     * is not an adaptive move (e.g. a MoveStraightPIDAction) runs in between and moves the robot, so the path is
     * planned right during init. Call before init precompute starts. If the robot isn't within REPLAN_DISTANCE_MM
     * of it when this move starts, it still replans from the live position.
     */
    @Override
    public void setPlanStartPosition(Position start) {
        this.planStartPosition = start == null ? null : new Position(start);
    }

    @Override
    public void setMaxTimeOutMS(double maxTimeOutMS) {
        this.maxTimeOutMS = maxTimeOutMS;
    }

    @Override
    public void setFinalSearchRadiusMM(double searchRadiusMM){
        this.lastSearchRadius = searchRadiusMM;
    }

    @Override
    public void setLookAheadRadius(double radiusMM){
        this.LOOK_AHEAD_RADIUS_MM = radiusMM;
    }

    @Override
    public double getLastSearchRadiusMM() {
        return lastSearchRadius;
    }

    @Override
    public void setFinalAngleLockingThresholdDeg(double finalAngleLockingThresholdDegree) {
        this.finalAngleLockingThreshholdDeg = finalAngleLockingThresholdDegree;
    }

    @Override
    public void setPathAngleToleranceDeg(double pathAngleToleranceDeg) {}

    @Override
    public void setEnablePowerScalingForPath(boolean enablePowerScalingForPath) {}
}