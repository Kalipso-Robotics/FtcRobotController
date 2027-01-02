package org.firstinspires.ftc.teamcode.kalipsorobotics.modules.shooter;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig.OUT_OF_RANGE_THRESHOLD;
import static org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig.hoodFlipDirection;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterInterpolationConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Point;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KMotor;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KServo;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.OpModeUtilities;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayDeque;

public class Shooter {
    public static final String TAG = "Robot_Shooter";
    public static final String HOOD_TAG = "Robot_Hood";

    public static final double MM_TO_PIXEL_RATIO = 0.2608;

    public static final double GOAL_HEIGHT_MM = 750.0;//838
    public static final double GOAL_HEIGHT_PIXELS = GOAL_HEIGHT_MM * MM_TO_PIXEL_RATIO;

    public static final double HOOD_OFFSET = 0; // 0.25

    public final double TARGET_RPS_TOLERANCE = 1;

    private final OpModeUtilities opModeUtilities;

    /** Both flywheel motors: one loop on the first one's encoder (the second one's if that breaks, see KMotor.getRPS), the same power to both. */
    private final KMotor shooterMotor;

    private final KServo hood;

    private final ShooterLog shotLog;


    private final IShooterPredictor predictor;


    private double targetRPS;
    private double currentRPS;
    private double lastClampedRequest = Double.NaN;
    private final TargetRate targetRate = new TargetRate();
    private double kaOverride = Double.NaN;
    private volatile double feedBoostRPS = 0; // set by the main loop, read by the SOTM thread

    public Shooter(OpModeUtilities opModeUtilities) {

        this.opModeUtilities = opModeUtilities;
        DcMotor motor1 = opModeUtilities.getHardwareMap().dcMotor.get("shooter1"); // its encoder is the one used for RPS, shooter2's is the backup
        DcMotor motor2 = opModeUtilities.getHardwareMap().dcMotor.get("shooter2");
        motor1.setDirection(ShooterConfig.SHOOTER_MOTOR_DIRECTION);
        motor2.setDirection(ShooterConfig.SHOOTER_MOTOR_2_DIRECTION);
        motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // raw power: our kF/kP + voltage comp are the only velocity loop
        motor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // One PID for both: they share a shaft, so motor2 gets the same power as motor1.
        shooterMotor = new KMotor(motor1, ShooterConfig.kp, ShooterConfig.ki, ShooterConfig.kd, ShooterConfig.kV, ShooterConfig.ks)
                .addFollower(motor2);
        Servo hood = opModeUtilities.getHardwareMap().servo.get("hood");
        this.hood = new KServo(hood, KServo.AXON_MAX_SPEED_DEG_PER_SEC, 255, ShooterConfig.MIN_HOOD, hoodFlipDirection)
                .setLimits(ShooterConfig.MIN_HOOD, ShooterConfig.MAX_HOOD);

        this.targetRPS = 0;

        predictor = new ShooterInterpolationDataLookup();
        shotLog = new ShooterLog(opModeUtilities);
    }

    public double getHoodPosition() {
        return hood.getPosition();
    }

    public double getRPS() {
        return shooterMotor.getRPS();
    }

    /** Both shooter encoders are dead: see KMotor.hasNoEncoderSignal. */
    public boolean hasNoEncoderSignal() {
        return shooterMotor.hasNoEncoderSignal();
    }

    public boolean isAtTargetRPS(double effectiveTolerance) {
        boolean isWithinTarget = shooterMotor.isAtTargetRPS(effectiveTolerance);
        if (KLog.isDebug()) {
            KLog.d(TAG, () -> "event=atTargetCheck targetRps=" + targetRPS +
                    " currentRps=" + currentRPS +
                    " delta=" + (targetRPS - currentRPS) +
                    " power=" + shooterMotor.getPower() +
                    " voltage=" + SharedData.getVoltage() +
                    " withinTarget=" + isWithinTarget +
                    " tolerance=" + effectiveTolerance);
        }
        return isWithinTarget;
    }

    public boolean isRunning() {
        return Math.abs(shooterMotor.getPower()) > 0;
    }


    public KServo getHood() {
        return hood;
    }

    /** Both motors: every power command goes to both, RPS comes from the first (the second if its encoder breaks), counts always from the first. */
    public KMotor getShooterMotor() {
        return shooterMotor;
    }

    /**
     * Calculate shooter parameters based on distance to target
     *
     * @param distanceMM distance to target in millimeters
     * @return shooter parameters containing RPS and hood position
     */
    public IShooterPredictor.ShooterParams getPrediction(double distanceMM) {
        if (distanceMM > OUT_OF_RANGE_THRESHOLD) {
            if (KLog.isDebug()) {
                KLog.d(TAG, () -> "event=outOfRangeFallback distanceMm=" + distanceMM +
                        " fallbackMm=" + ShooterInterpolationConfig.FALLBACK_OUT_OF_RANGE_DISTANCE_MM);
            }
            return predictor.predict(ShooterInterpolationConfig.FALLBACK_OUT_OF_RANGE_DISTANCE_MM);
        }
        return predictor.predict(distanceMM);
    }

    /**
     * Set hood position based on distance to target
     *
     * @param distanceMM distance to target in millimeters
     */
    private void setCalculatedHood(double distanceMM) {
        IShooterPredictor.ShooterParams params = getPrediction(distanceMM);

        // Note: This does NOT set motor power - use ShooterReady action for power ramping
        // This only sets the hood position
        // Hood offset is already included in predictor implementations
        if (KLog.isDebug()) {
            KLog.d(HOOD_TAG, () -> "event=setFromDistance distanceMm=" + distanceMM +
                    " from=" + hood.getPosition() + " to=" + params.hoodPosition);
        }
        hood.setPosition(params.hoodPosition);
    }

    public void stop() {
        shooterMotor.stopAndResetPID();
        targetRate.reset();
        KLog.d(TAG, "event=stop");
    }

    /**
     * Set motor power directly
     *
     * @param power motor power (-1.0 to 1.0)
     */
    public void setPower(double power) {
        shooterMotor.setPower(power);
    }

    /** goToRPS for a target that does not follow the robot's distance: kA uses how fast the target itself changes. */
    public void goToRPS(double targetRPS) {
        goToRPS(targetRPS, kaGain() == 0 ? 0 : targetRate.update(System.nanoTime(), clampRPS(targetRPS)));
    }

    /**
     * Set target RPS using PID control. Every RPS command to the motor goes through here,
     * so the MAX_RPS clamp lives here.
     *
     * @param targetRPS desired rotations per second
     * @param targetAcceleration how fast targetRPS is changing, in RPS per second, for kA (see getTargetAcceleration)
     */
    public void goToRPS(double targetRPS, double targetAcceleration) {
        this.targetRPS = clampRPS(targetRPS);
        SharedData.refreshVoltage(opModeUtilities.getHardwareMap()); // autos never call KOpMode.updateActions
        currentRPS = shooterMotor.goToRPS(boostedTarget(this.targetRPS, feedBoostRPS), kaGain() * targetAcceleration);
        shotLog.record(this.targetRPS, currentRPS, shooterMotor.getLastRawPower(), shooterMotor.getLastPower(), SharedData.getVoltage());
        if (KLog.isDebug()) {
            KLog.d(TAG, () -> "event=goToRps targetRps=" + this.targetRPS + " currentRps=" + currentRPS
                    + " targetAccel=" + targetAcceleration);
        }
    }

    private double kaGain() {
        return Double.isNaN(kaOverride) ? ShooterConfig.kA : kaOverride;
    }

    /**
     * Flywheel acceleration needed to keep up with the robot, in RPS per second. Chain rule:
     * d(rps)/dt = d(rps)/d(distance) * d(distance)/dt, from the distance table's fitted slope and the robot's velocity.
     * 0 without any math while kA is 0.
     *
     * @param distanceMM the distance the target RPS was looked up at
     * @param target     the goal
     */
    public double getTargetAcceleration(double distanceMM, Point target) {
        PositionHistory.Motion motion = kaGain() == 0 ? null : SharedData.getShotMotion();
        if (motion == null) {
            return 0;
        }
        // ponytail: with SOTM on, distanceMM is to the virtual goal but the rate is still to the real one
        double acceleration = predictor.rpsPerMM(distanceMM) * distanceRate(motion, target);
        return Math.abs(acceleration) > ShooterConfig.KA_MAX_RATE ? 0 : acceleration; // an odometry reset, not driving
    }

    /** How fast the robot moves away from target, in mm per second: (x' * dx + y' * dy) / distance. */
    static double distanceRate(PositionHistory.Motion motion, Point target) {
        double dx = motion.x - target.getX();
        double dy = motion.y - target.getY();
        double distance = Math.sqrt(dx * dx + dy * dy);
        return distance < 1 ? 0 : (motion.vx * dx + motion.vy * dy) / distance * 1000; // motion is in mm per ms
    }

    /**
     * Clamp a requested RPS to [0, MAX_RPS]. Logs once per distinct out-of-range request (not every loop).
     */
    private double clampRPS(double requestedRPS) {
        double clamped = MathFunctions.clamp(requestedRPS, 0, ShooterInterpolationConfig.MAX_RPS);
        if (clamped != requestedRPS && requestedRPS != lastClampedRequest) {
            lastClampedRequest = requestedRPS;
            KLog.d(TAG, () -> "event=clampRps requested=" + requestedRPS + " max=" + ShooterInterpolationConfig.MAX_RPS);
        }
        return clamped;
    }

    /**
     * Continuously re-apply PID control toward the last commanded target RPS.
     *
     * Call this every loop iteration (even between actions) so the flywheel never coasts
     * or runs away during the gaps when no {@code ShooterRun} action is actively updating it.
     * When the target is 0 (e.g. after a STOP) the PID naturally floors to 0 power, so this
     * also keeps a stopped flywheel stopped.
     */
    public void holdTargetRPS() {
        goToRPS(targetRPS);
    }

    /**
     * Get the target RPS for a given position and target
     *
     * @param currentPosition current robot position from odometry (x, y, theta)
     * @param target          target point to shoot at
     * @return target RPS for the shooter
     */
    public double getDistance(Position currentPosition, Point target) {
        double dx = target.getX() - currentPosition.getX();
        double dy = target.getY() - currentPosition.getY();
        double distance = Math.sqrt((dx * dx) + (dy * dy));
        return distance;
    }

    public double getTargetRPS(Position currentPosition, Point target) {
        // Calculate distance between current position and target (ignoring theta)
        double distance = getDistance(currentPosition, target);

        IShooterPredictor.ShooterParams params = getPrediction(distance);

        if (KLog.isDebug()) {
            KLog.d(TAG, () -> "event=predict x=" + currentPosition.getX() + " y=" + currentPosition.getY() +
                    " targetX=" + target.getX() + " targetY=" + target.getY() +
                    " distanceMm=" + distance + " rps=" + params.shooterRPS + " hood=" + params.hoodPosition);
        }

        return params.shooterRPS;
    }

    /**
     * Update hood position based on current position and target
     *
     * @param currentPosition current robot position from odometry (x, y, theta)
     * @param target          target point to shoot at
     */
    public void updateHoodFromPosition(Position currentPosition, Point target) {
        // Calculate distance between current position and target (ignoring theta)
        double dx = target.getX() - currentPosition.getX();
        double dy = target.getY() - currentPosition.getY();
        double distance = Math.sqrt((dx * dx) + (dy * dy));

        // Use distance as xMM to set hood position
        setCalculatedHood(distance);
    }

    public static double mmToPixel(double mm) {
        return mm * MM_TO_PIXEL_RATIO;
    }

    public static double pixelToMM(double pixel) {
        return pixel / MM_TO_PIXEL_RATIO;
    }

    public void setTargetRPS(double targetRPS) {
        this.targetRPS = clampRPS(targetRPS);
        shooterMotor.setTargetRPS(this.targetRPS);

    }

    /** Extra RPS while balls feed (ShooterConfig.FEED_BOOST_RPS). ShootAllAction sets it, and puts it back to 0. */
    public void setFeedBoost(double rps) {
        feedBoostRPS = rps;
    }

    /** A stopped flywheel stays stopped, and MAX_RPS still holds. */
    static double boostedTarget(double targetRPS, double boostRPS) {
        return targetRPS <= 0 ? targetRPS : MathFunctions.clamp(targetRPS + boostRPS, 0, ShooterInterpolationConfig.MAX_RPS);
    }

    /** This Shooter's kA instead of ShooterConfig.kA, so FlywheelTuner can try values without changing the shared config. */
    public void setKa(double kA) {
        kaOverride = kA;
    }

    /**
     * How fast the target RPS is changing, for kA when the target is not from the robot's distance (FlywheelTuner). Measured against the target at least WINDOW_NS ago, so a second call in
     * the same cycle (holdTargetRPS + ShooterRun) gives the same answer. Jumps (switching goals, spin-up) count as 0.
     */
    public static class TargetRate {
        private static final long WINDOW_NS = 50_000_000L;
        private static final long GAP_NS = 250_000_000L; // not called for this long: the old target says nothing about now
        private final ArrayDeque<double[]> history = new ArrayDeque<>(); // {ns, target}; doubles hold 100 days of ns exactly

        public double update(long nowNs, double target) {
            if (!history.isEmpty() && nowNs - history.peekLast()[0] > GAP_NS) {
                history.clear();
            }
            history.addLast(new double[]{nowNs, target});
            double[] old = null;
            while (nowNs - history.peekFirst()[0] >= WINDOW_NS) {
                old = history.pollFirst();
            }
            if (old == null) {
                return 0;
            }
            history.addFirst(old); // the newest one that is old enough stays for the next call
            double rate = (target - old[1]) / ((nowNs - old[0]) / 1e9);
            return Math.abs(rate) > ShooterConfig.KA_MAX_RATE ? 0 : rate;
        }

        public void reset() {
            history.clear();
        }
    }
}
