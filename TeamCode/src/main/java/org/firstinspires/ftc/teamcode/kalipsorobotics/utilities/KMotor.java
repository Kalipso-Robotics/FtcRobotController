package org.firstinspires.ftc.teamcode.kalipsorobotics.utilities;

import static org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterInterpolationConfig.DEFAULT_VOLTAGE;

import org.firstinspires.ftc.teamcode.kalipsorobotics.PID.PIDFController;
import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.ShooterConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.CalculateTickPer;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.ArrayList;
import java.util.List;

/**
 * Utility class for DC motors with RPS control
 * Provides smart power ramping to achieve target RPS quickly
 */
public class KMotor {
    private static final String TAG = "Robot_KMotor";
    private final DcMotorEx motor;
    /** More motors on the same shaft: always the same power as motor. Their encoders are the backup for its encoder, see getRPS. */
    private final List<DcMotorEx> followers = new ArrayList<>();

    /**
     * Encoders on one shaft that differ by more than this: the slow one is broken. An unplugged encoder reads 0 or one count
     * of noise (0.71 RPS). Working ones differ by a count or two.
     */
    private static final double ENCODER_MISMATCH_RPS = 3;
    /** The Driver Station warning waits this long, so one odd reading does not raise it. Switching encoders does not wait. */
    private static final long ENCODER_WARNING_NS = 250_000_000L;
    private long mismatchSinceNs = 0;
    private boolean mismatch = false;
    private boolean encoderWarned = false;

    // Every encoder on the shaft dead: power on, but none of them turns. Then the PID would run at full power for ever.
    private static final double NO_SIGNAL_RPS = 2; // above the 0.71 RPS noise of an unplugged encoder
    private static final double NO_SIGNAL_MIN_POWER = 0.3; // enough power to turn the wheel
    private static final long NO_SIGNAL_NS = 500_000_000L;
    private static final long BLIND_SPIN_UP_NS = 2_000_000_000L; // TODO-measure: nobody sees the speed, so wait this long
    private long stillSinceNs = 0;      // 0 = it turns, or has no power
    private long blindSpinUpStartNs = 0; // 0 = not spinning up without encoders
    private volatile boolean noEncoderSignal = false;

    // RPS tracking
    private double prevTicks = 0;
    private double prevTimeMS;

    // PIDF controller for RPS control
    private final PIDFController pidfController;
    private double targetRPS = 0;

    private double targetTicks = 0;

    // Power limits
    private static final double MAX_POWER = 1.0;
    private static final double MIN_POWER = -1;
    private int ticksOffset = 0;
    private double lastRawPower = 0; // last goToRPS, before voltage scaling
    private double lastPower = 0;

    // Default PIDF constants - tune these values for optimal RPS control
    // These values are designed to prevent overshoot while reaching target quickly
//    private static final double DEFAULT_KP = 0.05;   // Proportional - moderate correction
//    private static final double DEFAULT_KI = 0.0001; // Integral - small to prevent wind-up
//    private static final double DEFAULT_KD = 0.01;   // Derivative - strong to prevent overshoot
//    private static final double DEFAULT_KF = 0.01;   // Feedforward - base power per RPS



    private final ElapsedTime elapsedTime;

    public KMotor(DcMotor motor, double kp, double ki, double kd, double kf, double ks) {
        this.motor = (DcMotorEx) motor;
        this.prevTicks = motor.getCurrentPosition();
        this.prevTimeMS = System.currentTimeMillis();
        this.elapsedTime = new ElapsedTime();
        // Always a velocity loop: the legacy constructor turns kf = 0 into a position loop, which ignores any later setKf.
        this.pidfController = PIDFController.flywheel("KMotor_" + motor.getDeviceName(), kp, ki, kd, kf).staticFriction(ks).build();
    }

    public KMotor(DcMotor motor, double kp, double ki, double kd, double kf) {
        this(motor, kp, ki, kd, kf, 0);
    }

    /** Adds a motor that turns the same shaft. Set its direction first: a wrong one fights this motor. */
    public KMotor addFollower(DcMotor follower) {
        followers.add((DcMotorEx) follower);
        return this;
    }

    /**
     * Calculate current RPS of the motor. If a follower on the same shaft reads clearly faster, this motor's encoder is
     * broken or unplugged, and the follower's RPS is returned instead.
     * @return current rotations per second
     */
    public double getRPS() {/*
        double currentTicks = motor.getCurrentPosition();
        double currentTimeMS = System.currentTimeMillis();
        double deltaTicks = Math.abs(currentTicks - prevTicks);
        double deltaRotation = CalculateTickPer.ticksToRotation6000RPM(deltaTicks);
        double deltaTimeMS = currentTimeMS - prevTimeMS;
        // Avoid division by zero
        if (deltaTimeMS < 10) {
            KLog.d("KMotor", "getRPS: Time delta too small (" + deltaTimeMS + "ms), returning previous RPS");
            return prevRPS;
        }

        KLog.d("KMotor", "getRPS: deltaTicks: " + deltaTicks + ", deltaRotation: " + deltaRotation + ", deltaTimeMS: " + deltaTimeMS);


        // If too much time has passed (>500ms), reset tracking and return 0
        // This prevents inaccurate readings when getRPS() hasn't been called for a while
        if (deltaTimeMS > 1000) {
            prevTicks = currentTicks;
            prevTimeMS = currentTimeMS;
            KLog.d("KMotor", "getRPS: Time delta too large (" + deltaTimeMS + "ms), resetting tracking");
            return CalculateTickPer.ticksToRotation6000RPM(motor.getVelocity());
        }



        double rps = (deltaRotation) / (deltaTimeMS / 1000.0);
        prevTicks = currentTicks;
        prevTimeMS = currentTimeMS;
        prevRPS = rps;
        return rps;*/
        double mainRPS = CalculateTickPer.ticksToRotation6000RPM(motor.getVelocity());
        double fastest = mainRPS;
        DcMotorEx slow = null; // the motor whose encoder is broken
        for (DcMotorEx follower : followers) {
            double followerRPS = CalculateTickPer.ticksToRotation6000RPM(follower.getVelocity());
            if (followerRPS - mainRPS > ENCODER_MISMATCH_RPS) {
                slow = motor;
                fastest = Math.max(fastest, followerRPS);
            } else if (mainRPS - followerRPS > ENCODER_MISMATCH_RPS && slow == null) {
                slow = follower;
            }
        }
        warnAboutEncoder(slow);
        double rps = fastest;
        KLog.d("KMotor", () -> "getRPS: " + rps + " main=" + mainRPS);
        return rps;
    }

    /** Names the broken encoder on the Driver Station, once per OpMode. Synchronized: TeleOp reads RPS from two threads. */
    private synchronized void warnAboutEncoder(DcMotorEx broken) {
        if (encoderWarned) {
            return;
        }
        if (broken == null) {
            mismatch = false;
            return;
        }
        long now = System.nanoTime();
        if (!mismatch) {
            mismatch = true;
            mismatchSinceNs = now;
        } else if (now - mismatchSinceNs > ENCODER_WARNING_NS) {
            encoderWarned = true;
            // Only the flywheel has followers. The SDK does not give a motor its config name, so: shooter1 = motor, shooter2 = first follower.
            RobotLog.addGlobalWarningMessage("BAD ENCODER: shooter" + (followers.indexOf(broken) + 2)
                    + ". Check its cable. RPS now comes from the other one.");
        }
    }

    /**
     * Set target RPS and adjust motor power to achieve it in the fastest way
     * This method calculates current RPS and adjusts power accordingly using PID control
     * Does not start from the beginning - uses current state for smart ramping
     *
     * @param targetRPS desired rotations per second
     */
    public double goToRPS(double targetRPS) {
        return goToRPS(targetRPS, 0);
    }

    /**
     * goToRPS plus extraPower (Shooter's kA term), added to the PIDF output before voltage scaling and the clamp.
     */
    public double goToRPS(double targetRPS, double extraPower) {
        this.targetRPS = targetRPS;

        // Get current RPS
        double currentRPS = getRPS();
        checkEncoderSignal(currentRPS, targetRPS);

        double voltage = SharedData.getVoltage();
        // Scale power up as the battery sags so the same target RPS gets the same effective power.
        double scale = voltageScale(voltage);
        // No encoder signal: no error, so only kV and ks are left, the power that holds targetRPS.
        // The limits are the raw powers that give motor power 0 and 1, shifted so they apply to PIDF + extraPower together.
        double rawPower = pidfController.calculate(noEncoderSignal ? targetRPS : currentRPS, targetRPS, -extraPower, MAX_POWER / scale - extraPower) + extraPower;
        double newPower = shapePower(rawPower, voltage);
        setPower(newPower);
        lastRawPower = rawPower;
        lastPower = newPower;

        if (KLog.isDebug()) {
            double power = newPower;
            KLog.d(TAG, () -> String.format(
                    "event=goToRps motor=%s targetRps=%.2f currentRps=%.2f error=%.2f rawPower=%.3f power=%.3f voltage=%.2f voltageScale=%.3f",
                    motor.getDeviceName(), targetRPS, currentRPS, (targetRPS - currentRPS), rawPower, power, voltage,
                    scale));
        }
        return currentRPS;
    }

    /** Sets noEncoderSignal. Only for motors that share a shaft (the flywheel). Any encoder that turns again ends it. */
    private synchronized void checkEncoderSignal(double currentRPS, double targetRPS) {
        if (followers.isEmpty()) {
            return;
        }
        long now = System.nanoTime();
        if (Math.abs(currentRPS) >= NO_SIGNAL_RPS) {
            noEncoderSignal = false;
            stillSinceNs = 0;
        } else if (lastPower < NO_SIGNAL_MIN_POWER) {
            stillSinceNs = 0;
        } else if (stillSinceNs == 0) {
            stillSinceNs = now;
        } else if (!noEncoderSignal && now - stillSinceNs > NO_SIGNAL_NS) {
            noEncoderSignal = true;
            blindSpinUpStartNs = 0;
            KLog.e(TAG, "event=noEncoderSignal power=" + lastPower);
            RobotLog.addGlobalWarningMessage("BOTH SHOOTER ENCODERS: NO SIGNAL. Check both cables. Using the fixed backup shot.");
        }
        if (!noEncoderSignal || targetRPS <= 0) {
            blindSpinUpStartNs = 0;
        } else if (blindSpinUpStartNs == 0) {
            blindSpinUpStartNs = now;
        }
    }

    /** True while the motor has power but no encoder on its shaft turns. */
    public boolean hasNoEncoderSignal() {
        return noEncoderSignal;
    }

    /** Raw power to motor power: voltage compensation first, then the 0 to 1 limit, so full power is full at any battery voltage. */
    public static double shapePower(double rawPower, double voltage) {
        return MathFunctions.clamp(rawPower * voltageScale(voltage), 0, MAX_POWER);
    }

    /** Voltage compensation factor for shooter power: 1 at DEFAULT_VOLTAGE, or when no voltage has been read yet. */
    public static double voltageScale(double voltage) {
        return voltage > 0 ? Math.pow(DEFAULT_VOLTAGE / voltage, ShooterConfig.VOLTAGE_COMP_EXPONENT) : 1;
    }

    /** (DEFAULT_VOLTAGE / voltage)^exponent: 1 at DEFAULT_VOLTAGE, when exponent is 0, or when no voltage has been read yet. */
    public static double voltageScale(double voltage, double exponent) {
        return voltage > 0 ? Math.pow(DEFAULT_VOLTAGE / voltage, exponent) : 1;
    }

    public double clampPower(double power, double max_power, double min_power) {
        return Math.max(min_power, Math.min(power, max_power));
    }
    public double clampPower(double power) {
        return clampPower(power, 1, -1);
    }
    public void goToTargetTicks(int targetTicks) {
        this.targetTicks = targetTicks;

        int currentTicks = motor.getCurrentPosition();
        // Error = where we want to be - where we are
        int error = targetTicks - currentTicks;
        double newPower = clampPower(pidfController.calculateFromError(error));
        setPower(newPower);
        KLog.d("KMotor", () -> String.format(
                "Target: %d Ticks, Current: %d Ticks, Error: %d, Power: %.3f, MinPower: %.3f, MaxPower: %.3f",
                targetTicks, currentTicks, error, newPower, -1.0, 1.0
        ));
    }


    /**
     * Check if motor has reached target RPS within tolerance
     * @param tolerance acceptable error in RPS
     * @return true if current RPS is within tolerance of target
     */
    public synchronized boolean isAtTargetRPS(double tolerance) {
        if (noEncoderSignal) { // the speed is unknown: ready after a fixed spin-up time
            return blindSpinUpStartNs != 0 && System.nanoTime() - blindSpinUpStartNs > BLIND_SPIN_UP_NS;
        }
        double currentRPS = getRPS();
        KLog.d("KMotor", () -> "Current RPS: " + currentRPS + " Target RPS: " + targetRPS);
        boolean isAtTarget = (Math.abs(currentRPS - targetRPS) < tolerance); // changed <= to < (11/21)
        if (isAtTarget) {
            KLog.d("ShooterReady", "RPS within tolerance - Ready!");
        }

        return isAtTarget;
    }

    /**
     * Reset PIDF state (useful when starting a new control sequence)
     */
    public void resetPID() {
        pidfController.reset();
        prevTicks = motor.getCurrentPosition();
        prevTimeMS = System.currentTimeMillis();
    }

    /**
     * Set motor power directly (bypasses RPS control)
     * @param power motor power (-1.0 to 1.0)
     */
    public void setPower(double power) {
        motor.setPower(power);
        for (DcMotorEx follower : followers) {
            follower.setPower(power);
        }
    }

    /** Powers one motor of the shaft and turns the others off, to check each one alone. 0 = the main motor, 1 = the first follower. */
    public void setPowerOfOne(int index, double power) {
        motor.setPower(index == 0 ? power : 0);
        for (int i = 0; i < followers.size(); i++) {
            followers.get(i).setPower(index == i + 1 ? power : 0);
        }
    }

    /**
     * Get current motor power
     * @return current power setting
     */
    public double getPower() {
        return motor.getPower();
    }

    /**
     * Stop the motor
     */
    public synchronized void stopAndResetPID() {
        setPower(0);
        lastPower = 0;
        stillSinceNs = 0;
        blindSpinUpStartNs = 0;
        resetPID();
    }

    /**
     * Get the target RPS
     * @return target RPS
     */
    public double getTargetRPS() {
        return targetRPS;
    }

    /**
     * Get the PIDF controller for tuning
     * @return the PIDF controller
     */
    public PIDFController getPIDFController() {
        return pidfController;
    }

    /**
     * Get the underlying DcMotor object
     * @return the motor
     */
    public DcMotorEx getMotor() {
        return motor;
    }

    /**
     * Set the motor's zero power behavior
     * @param behavior zero power behavior
     */
    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        motor.setZeroPowerBehavior(behavior);
        for (DcMotorEx follower : followers) {
            follower.setZeroPowerBehavior(behavior);
        }
    }

    /**
     * Set the main motor's direction (not the followers')
     * @param direction motor direction
     */
    public void setDirection(DcMotor.Direction direction) {
        motor.setDirection(direction);
    }

    /**
     * Get current encoder position
     * @return encoder ticks
     */
    public int getCurrentPosition() {
        return motor.getCurrentPosition() + ticksOffset;
    }

    public void setTicksOffset(int ticksOffset) {
        this.ticksOffset = ticksOffset;
    }
    public void setTargetRPS(double targetRPS) {
        this.targetRPS = targetRPS;
    }

    public double getLastRawPower() {
        return lastRawPower;
    }

    public double getLastPower() {
        return lastPower;
    }
}
