package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.shooter;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig.MAX_HOOD;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig.MIN_HOOD;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig.shouldBangBangCompensate;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterInterpolationConfig.*;

import android.annotation.SuppressLint;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.SOTM;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.ShooterRunMode;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.IShooterPredictor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter.Shooter;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * update(), setShooterRunMode() and stop() command the flywheel and hood, so they share this object's lock: in TeleOp the
 * SOTM thread updates it (OpModeUtilities.runSOTMExecutorService) while the main loop changes modes. The fields the other
 * thread reads are volatile, so getters never wait for a motor write.
 */
@Config
public class ShooterRun extends Action {
    public static final String TAG = "Shooting_ShooterRun";

    public static double FAR_TOLERANCE = 0.60; // TODO-measure
    public static double MIDDLE_TOLERANCE = 0.60; // TODO-measure
    // RPS reads in 0.714 steps (20 ticks/s, 28 CPR), so keep this above one step: at 0.60 the reading just below the target was
    // out and restarted the wait, and a shot at the right speed waited the full 1 s (log 2026-12-30 23:41, shot 4).
    public static double NEAR_TOLERANCE = 0.72;
    private final OpModeUtilities opModeUtilities;
    private volatile ShooterRunMode shooterRunMode = ShooterRunMode.SHOOT_USING_CURRENT_POINT;
    private final Shooter shooter;
    private volatile Point targetPoint;
    private Point launchPoint;
    private volatile ElapsedTime rpsInRangeTimer;
    private ElapsedTime rampUpTimeTimer;


    // For direct RPS mode
    private volatile double targetRPS = 0;
    private volatile double targetHoodPosition = 0;
    private volatile double distanceMM = -1;
    ElapsedTime elapsedTime;

    private boolean useOdometry = true;
    private static final double HOOD_SERVO_STEP = 0.0005;
    private volatile boolean isWithinRange = false;
    private volatile boolean atTargetRPS = false; // RPS in tolerance on the last update (before the stabilize hold)

    private volatile double currentRPS = 0;

    private DcMotor.ZeroPowerBehavior prevMode;

    public ShooterRun(OpModeUtilities opModeUtilities, Shooter shooter, double targetRPS, double targetHoodPosition) {
        this.opModeUtilities = opModeUtilities;
        this.shooterRunMode = ShooterRunMode.SHOOT_USING_TARGET_RPS_HOOD;
        this.shooter = shooter;
        this.targetPoint = null;
        this.name = "ShooterRun";
        elapsedTime = new ElapsedTime();
        this.distanceMM = -1;
        this.targetRPS = targetRPS;
        this.targetHoodPosition = targetHoodPosition;
    }

    public ShooterRun(OpModeUtilities opModeUtilities, Shooter shooter, Point targetPoint, Point launchPoint) {
        this.opModeUtilities = opModeUtilities;
        this.shooterRunMode = ShooterRunMode.SHOOT_USING_FIXED_POINT;
        this.shooter = shooter;
        this.targetPoint = targetPoint;
        this.name = "ShooterRun";
        elapsedTime = new ElapsedTime();
        this.launchPoint = launchPoint;
        this.distanceMM = 0;
        this.targetRPS = 0;
        this.targetHoodPosition = 0;
    }

    public ShooterRun(OpModeUtilities opModeUtilities, Shooter shooter, Point targetPoint) {
        this.opModeUtilities = opModeUtilities;
        this.shooterRunMode = ShooterRunMode.SHOOT_USING_CURRENT_POINT;
        this.shooter = shooter;
        this.targetPoint = targetPoint;
        this.name = "ShooterRun";
        elapsedTime = new ElapsedTime();
        this.distanceMM = -1;
    }

    public boolean isWithinRange() {
        if (KLog.isDebug()) {
            KLog.d(TAG, () -> "event=isWithinRange power=" + shooter.getShooterMotor().getPower() + " currentRps=" + currentRPS +
                    " targetRps=" + targetRPS + " withinRange=" + isWithinRange);
        }
        return isWithinRange;
    }

    @SuppressLint("DefaultLocale")
    @Override
    public synchronized void update() {
        currentRPS = shooter.getRPS();
        if (!hasStarted) {
            shooter.getShooterMotor().resetPID();

            rpsInRangeTimer = new ElapsedTime();
            hasStarted = true;
            rampUpTimeTimer = new ElapsedTime();
            KLog.d(TAG, () -> "event=start targetRps=" + targetRPS + " targetHood=" + targetHoodPosition + " distanceMm=" + distanceMM
                    + " pidf=" + shooter.getShooterMotor().getPIDFController());
            elapsedTime.reset();
        }

        if (KLog.isDebug()) {
            KLog.d(TAG, () -> "currentRps=" + currentRPS + " isDone=" + isDone);
        }

        IShooterPredictor.ShooterParams params;

        switch (shooterRunMode) {
            case STOP:
                shooter.stop();
                // Zero the target so the continuous hold (Shooter.holdTargetRPS) keeps the
                // flywheel stopped instead of spinning it back up to the last shooting target.
                shooter.setTargetRPS(0);
                targetRPS = 0;
                SharedData.setShooterRPS(0, currentRPS);
                logPowerIfZero();
                return;
            case SHOOT_USING_TARGET_RPS_HOOD:
                // Direct RPS mode
                distanceMM = -1;
                KLog.d("ShooterRun_SHOOT_USING_TARGET_RPS_HOOD", () -> "Using direct RPS mode, TargetRps " + targetRPS + " Target Hood " + targetHoodPosition);
                break;
            case SHOOT_USING_DISTANCE:
                KLog.e("ShooterRun_SHOOT_USING_DISTANCE", "Distance: " + distanceMM);
                params = getPrediction(distanceMM);
                this.targetRPS = params.shooterRPS;
                this.targetHoodPosition = params.hoodPosition;
                break;
            case SHOOT_USING_FIXED_POINT:
                if (launchPoint == null) {
                    KLog.e("ShooterRun_SHOOT_USING_FIXED_POINT", "Launch Point Null");
                }
                KLog.d("ShooterRun_SHOOT_USING_FIXED_POINT", () -> "Launch Point " + launchPoint);
                distanceMM = targetPoint.distanceTo(launchPoint);
                params = getPrediction(distanceMM);
                this.targetRPS = params.shooterRPS;
                this.targetHoodPosition = params.hoodPosition;
                KLog.d("ShooterRun_SHOOT_USING_FIXED_POINT", "TargetRPS: " + targetRPS + " distanceMM: " + distanceMM);
                break;
            case SHOOT_USING_CURRENT_POINT:
                double currentDist = getCurrentDistanceMM();
                distanceMM = currentDist;
                if (currentDist == -1) {
                    KLog.d("ShooterRun_SHOOT_USING_CURRENT_POINT", "NO DISTANCE FOUND, NOT CHANGING RPS OR HOOD");
                } else {
                    params = getPrediction(currentDist);
                    this.targetRPS = params.shooterRPS;
                    this.targetHoodPosition = params.hoodPosition;
                    KLog.d("ShooterRun_SHOOT_USING_CURRENT_POINT", () -> "TargetRPS: " + targetRPS);
                }
                break;
        }
        boolean noEncoderSignal = shooter.hasNoEncoderSignal();
        if (noEncoderSignal && targetRPS > 0) { // the fixed backup shot, whatever the mode and distance
            params = shooter.getPrediction(NO_ENCODER_DISTANCE_MM);
            this.targetRPS = params.shooterRPS;
            this.targetHoodPosition = params.hoodPosition;
        }
        shooter.setTargetRPS(targetRPS);
        SharedData.setShooterRPS(targetRPS, currentRPS);
        KLog.d("ShooterRun_RunModeData", () -> "Running mode " + shooterRunMode + " targetRPS: " + targetRPS + " distance: " + distanceMM);

        double deltaRPS = targetRPS - currentRPS;
        double hoodCompensation = hoodCompensationEnabled
                ? MathFunctions.clamp(deltaRPS * hoodCompensateCoefficient, minHoodCompensate, maxHoodCompensate)
                : 0;
        double effectiveTargetHood = MathFunctions.clamp(targetHoodPosition + hoodCompensation, MIN_HOOD, MAX_HOOD);

        if (Math.abs(deltaRPS) > 1) {
            KLog.d("ShooterRun_Hood", () -> "================ Big drop: Hood Compensation: " + hoodCompensation + " effectiveTargetHood: " + effectiveTargetHood + " targetHoodPosition: " + targetHoodPosition + " Delta RPS: " + deltaRPS);
        } else {
            KLog.d("ShooterRun_Hood", () -> "Hood Compensation: " + hoodCompensation +
                    " effectiveTargetHood: " + effectiveTargetHood +
                    " targetHoodPosition: " + targetHoodPosition +
                    " Delta RPS: " + deltaRPS +
                    " Current RPS: " + currentRPS +
                    " Target RPS: " + targetRPS
            );
        }

        // Bang control for rapid accel/decel when error is large
        if (deltaRPS > ShooterConfig.accelBoostDeltaRPSThreshold && shouldBangBangCompensate) {
            // Need to ACCELERATE - current RPS too low
            if (prevMode != DcMotor.ZeroPowerBehavior.FLOAT) {
                shooter.getShooterMotor().setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                prevMode = DcMotor.ZeroPowerBehavior.FLOAT;
            }
            shooter.setPower(calculateEffectiveCompensationPower());
            KLog.d("ShooterRun_BangControl", () -> "BANG ACCEL: deltaRPS=" + deltaRPS + " (threshold=" + ShooterConfig.accelBoostDeltaRPSThreshold + ")");
        } else if (deltaRPS < ShooterConfig.decelBoostDeltaRPSThreshold && shouldBangBangCompensate) {
            // Need to DECELERATE - current RPS too high
            if (prevMode != DcMotor.ZeroPowerBehavior.BRAKE) {
                shooter.getShooterMotor().setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                prevMode = DcMotor.ZeroPowerBehavior.BRAKE;
            }
            shooter.setPower(0);
            KLog.d("ShooterRun_BangControl", () -> String.format("BANG DECEL: deltaRPS = %.2f, threshold = %.2f", deltaRPS, ShooterConfig.decelBoostDeltaRPSThreshold));
        } else {
            // Within threshold - use PID control for fine adjustment
            if (prevMode != DcMotor.ZeroPowerBehavior.FLOAT) {
                shooter.getShooterMotor().setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                prevMode = DcMotor.ZeroPowerBehavior.FLOAT;
            }
            if (shooterRunMode == ShooterRunMode.SHOOT_USING_CURRENT_POINT && distanceMM != -1 && !noEncoderSignal) {
                shooter.goToRPS(targetRPS, shooter.getTargetAcceleration(distanceMM, targetPoint));
            } else {
                shooter.goToRPS(targetRPS);
            }
            KLog.d("ShooterRun_BangControl", () -> String.format("PID CONTROL: deltaRPS = %.2f", deltaRPS));
        }

        // Debug: if the shooter motor power ended up at 0.0, dump the stack trace so we can
        // see which code path drove the power to zero during the routine.
        logPowerIfZero();

        // Update hood position
        // The hub sends whole microseconds, so smaller changes only repeat the same pulse and cost a hub write.
        shooter.getHood().setPosition(Math.round(effectiveTargetHood / HOOD_SERVO_STEP) * HOOD_SERVO_STEP);

        KLog.d("shooter_ready", () -> String.format(
            "Target: %.2f RPS, Hood: %.3f",
            targetRPS, targetHoodPosition
        ));


        atTargetRPS = shooter.isAtTargetRPS(calculateRPSTolerance());
        if (atTargetRPS) {
            if ((rpsInRangeTimer.milliseconds() > ShooterConfig.timeToStabilize)) {
                KLog.d("shooter_ready", () -> "Shooter is within range and READY. TargetRPS: " + targetRPS + " Current RPS: " + currentRPS + ". Ramp up time ms:" + rampUpTimeTimer.milliseconds());
                isWithinRange = true;
            } else {
                KLog.d("shooter_ready", () -> "Shooter within range, but waiting for time to stabilize. TargetRPS: " + targetRPS + " Current RPS: " + currentRPS);
                isWithinRange = false;
            }
        } else {
            KLog.d("shooter_ready", () -> "Shooter not within range." + currentRPS + " TARGET: " + targetRPS);
            rpsInRangeTimer.reset();
            isWithinRange = false;
        }

    }

    private IShooterPredictor.ShooterParams getPrediction(double currentDistanceMM) {
        KLog.d("shooter_ready", () -> "We using odo pos to target position: " + targetPoint);
        IShooterPredictor.ShooterParams params = shooter.getPrediction(currentDistanceMM);
        KLog.d("shooter_ready", () -> "Distance: " + currentDistanceMM + " params: " + params);
        return params;
    }

    private double getOdometryDistanceMM() {
        // The direct RPS constructor has no target; ShootAllAction still flips to CURRENT_POINT after the feed.
        // -1 = no distance: CURRENT_POINT then holds the RPS and hood it already has.
        if (targetPoint == null) {
            KLog.d("ShooterRun_Distance", "No target point, no distance");
            return -1;
        }
        double odometryDistanceMM = getDistanceToTargetFromCurrentPos(targetPoint);
        KLog.d("ShooterRun_Distance", () -> "Odometry distance: " + odometryDistanceMM + " mm");
        return odometryDistanceMM;
    }

    // Distance always comes from odometry (Limelight re-zeros odometry instead of overriding the distance).
    private double getCurrentDistanceMM() {
        return getOdometryDistanceMM();
    }

    /** The goal used for the distance in SHOOT_USING_CURRENT_POINT; RPS and hood follow it on the next update. */
    public void setTargetPoint(Point targetPoint) {
        this.targetPoint = targetPoint;
    }

    public Point getTargetPoint() {
        return targetPoint;
    }

    public void setLaunchPoint(Point launchPoint) {
        this.launchPoint = launchPoint;
    }

    public double getTargetRPS() {
        return targetRPS;
    }

    public double getTargetHoodPosition() {
        return targetHoodPosition;
    }

    public double getDistanceMM() {
        return distanceMM;
    }

    public Shooter getShooter() {
        return shooter;
    }

    public synchronized void stop() {
        setShooterRunMode(ShooterRunMode.STOP);
        shooter.stop();
        KLog.d("ShooterRun_Stop", "ShooterRun Stop");
    }

    public void setTargetHoodPosition(double targetHoodPosition) {
        this.targetHoodPosition = targetHoodPosition;
    }

    public synchronized void setShooterRunMode(ShooterRunMode shooterRunMode) {
        this.shooterRunMode = shooterRunMode;
        KLog.d("ShooterRun_Set_Mode", () -> "Mode Change -> Force Update. New Mode: " + shooterRunMode);
        this.update();

    }
    public ShooterRunMode getShooterRunMode() {
        return shooterRunMode;
    }


    public void setTargetRPS(double targetRPS) {
        this.targetRPS = targetRPS;
    }

    /** From the predicted pose while OdometryConfig.USE_PREDICTED_POSE is on. */
    public static double getDistanceToTargetFromCurrentPos(Point targetPoint) {
        SOTM.Solution sotm = SOTM.usableSolution();
        if (sotm != null) {
            return sotm.shotDistanceMM;
        }
        // From the turret pivot, like SOTM, so the distance table means the same thing with SOTM on or off.
        return Turret.launcherPoint(SharedData.getAimPosition()).distanceTo(targetPoint);
    }

    public void setUseOdometry(boolean useOdometry) {
        this.useOdometry = useOdometry;
        KLog.d(TAG, () -> "event=setUseOdometry useOdometry=" + useOdometry);
    }


    public double calculateRPSTolerance() {
        if (distanceMM > FAR_DISTANCE) {
            return FAR_TOLERANCE;
        } else if (distanceMM > NEAR_DISTANCE) {
            return MIDDLE_TOLERANCE;
        } else {
            return NEAR_TOLERANCE;
        }
    }

    public double calculateEffectiveCompensationPower() {
        if (distanceMM > NEAR_DISTANCE) {
            return ShooterConfig.BANG_POWER_FAR;
        } else {
            return ShooterConfig.BANG_POWER_NEAR;
        }
    }

    /** RPS in tolerance on the last update. isWithinRange() also wants it held for ShooterConfig.timeToStabilize. */
    public boolean isAtTargetRPS() {
        return atTargetRPS;
    }

    public double getCurrentRPS() {
        return currentRPS;
    }

    /**
     * When true, {@link #logPowerIfZero()} dumps a full stack trace every time the shooter power
     * is floored to 0 while a non-zero RPS is still wanted. This is a HEAVY diagnostic - a stack
     * walk plus ~30 logcat writes - and it runs inside the per-loop control path. Leaving it on
     * throttles the main loop and degrades everything that shares that loop (turret auto-align,
     * shooter RPS settling). Keep it false for normal driving/matches; flip it true only for a
     * focused debug session, then turn it back off.
     */
    public static boolean DEBUG_POWER_ZERO_STACK_TRACE = false;

    /**
     * Reads back the actual shooter motor power and, if it is 0.0, logs the full stack trace
     * to the debug log. This is a debugging aid to discover which caller / code path is
     * driving the shooter power to zero during the routine. Gated behind
     * {@link #DEBUG_POWER_ZERO_STACK_TRACE} so it is zero-cost during normal play.
     */
    private void logPowerIfZero() {
        if (!DEBUG_POWER_ZERO_STACK_TRACE) {
            return;
        }

        double power = shooter.getShooterMotor().getPower();

        boolean powerIsZero = Math.abs(power) < 1e-9;
        if (!powerIsZero) {
            return;
        }

        // Power 0 while target is 0 (STOP / park) is expected - just note it, no stack trace.
        if (Math.abs(targetRPS) < 1e-9) {
            KLog.d("ShooterRun_PowerZero", () -> "Power 0.0 with target 0 (expected stop) -> shooter: " +
                    power + " | mode: " + shooterRunMode);
            return;
        }

        // Power 0 while we still want a non-zero RPS is the bug we are hunting - dump the trace.
        KLog.d("ShooterRun_PowerZero", () -> "UNEXPECTED POWER 0.0 -> shooter: " + power +
                " | mode: " + shooterRunMode + " targetRPS: " + targetRPS + " currentRPS: " + currentRPS);

        StackTraceElement[] stackTrace = Thread.currentThread().getStackTrace();
        KLog.d("ShooterRun_PowerZero", "Power set to 0.0 - called from:");
        for (int i = 0; i < stackTrace.length; i++) {
            final int finalI = i;
            KLog.d("ShooterRun_PowerZero", () -> "  [" + finalI + "] " + stackTrace[finalI].toString());
        }
    }
}
