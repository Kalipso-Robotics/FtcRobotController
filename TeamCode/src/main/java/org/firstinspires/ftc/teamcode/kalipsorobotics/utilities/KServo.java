package org.firstinspires.ftc.teamcode.kalipsorobotics.utilities;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class KServo {
    public final static double AXON_MAX_SPEED_DEG_PER_SEC = 400;
    private final double servoSpeedDegPerSec; // degrees per sec Axon Max 4.8V: 428.57 deg/sec
    private final Servo servo;
    private final double rangeDegrees;
    private final double zeroPosition;
    private final boolean flipDirection;
    private double minPos = 0;
    private double maxPos = 1;

    private double targetPosition;
    private double lastPosition;
    private final ElapsedTime time = new ElapsedTime();
    private double currentPosition;
    private double currentTime;
    private double prevPosition;
    private double prevTime;
    private double startTime;
    private double estimatedFinishTime;
    private boolean isReleased = false;

    public KServo(Servo servo, double servoSpeedDegPerSec, double rangeDegrees, double zeroPosition, boolean flipDirection) {
        this.servo = servo;
        this.servoSpeedDegPerSec = servoSpeedDegPerSec;
        this.rangeDegrees = rangeDegrees;
        this.flipDirection = flipDirection;
        this.servo.setDirection(flipDirection ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        this.zeroPosition = zeroPosition;
        this.lastPosition = servo.getPosition();
    }

    public KServo(Servo servo) {
        this(servo, KServo.AXON_MAX_SPEED_DEG_PER_SEC, 255, 0, false);
    }

    /** Hard limits: setPosition / setTargetPosition clamp to [min, max]. getServo() bypasses them. */
    public KServo setLimits(double min, double max) {
        this.minPos = min;
        this.maxPos = max;
        return this;
    }

    private final int counter = 0;

    public double estimateTimeMs(double currentPosition, double targetPosition) {
        double deltaPosition = Math.abs(targetPosition - currentPosition);
        double time = deltaPosition * rangeDegrees * (1000 / servoSpeedDegPerSec);
        // 0.2 * 255 * (1000/400) = 127.5ms
        return time;
        //0.5 * 300deg * 0.25sec/60deg
    }

    /** Travel time estimate with the same safety margin setTargetPosition uses for isDone(). */
    public double estimateFinishTimeMs(double currentPosition, double targetPosition) {
        return estimateTimeMs(currentPosition, targetPosition) * 1.25;
    }

    public void setTargetPosition(double position) {
        // While released, getPosition() is a rounded read back from the hub: the last target is where the servo was left.
        lastPosition = isReleased ? targetPosition : servo.getPosition();
        targetPosition = MathFunctions.clamp(position, minPos, maxPos);
        if (Math.abs(lastPosition - targetPosition) >= 0.000001) {
            estimatedFinishTime = estimateFinishTimeMs(lastPosition, targetPosition);
            startTime = System.currentTimeMillis();
            servo.setPosition(targetPosition); // also turns a released servo back on
            isReleased = false;
        }


//        time.reset();
    }

    /**
     * Cuts the servo signal so it stops holding and rests. The next setTargetPosition to a different position (or any
     * setPosition) powers it again; repeating the current target leaves it off.
     */
    public void release() {
        if (!isReleased && servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmDisable();
            isReleased = true;
        }
    }

    /**
     * Turns the servo signal on at the position last commanded. Every servo is off when an OpMode starts, and a move to
     * where it already reads is never sent, so without this a servo left at its start position stays limp.
     */
    public void hold() {
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmEnable();
            isReleased = false;
        }
    }

    public boolean isReleased() {
        return isReleased;
    }

    /** Time since setTargetPosition last started a move. */
    public double getMsSinceMoveStart() {
        return getTime() - startTime;
    }

    public double getCurrentPosition() {
//        double distanceToGo = targetPosition - prevPosition;
//
//        currentTime = time.milliseconds();
//        currentPosition =
//                targetPosition - (distanceToGo - (servoSpeed * (prevTime - currentTime)));
//        prevPosition = currentPosition;
//        prevTime = currentTime;
//        return currentPosition;

        return getServo().getPosition();
    }

    public double getTime() {
        return System.currentTimeMillis();
    }

    public boolean isDone() {
        double deltaTime = (getTime() - startTime);
        KLog.d("KServo_isDone", () -> "time " + deltaTime + " estimated " + estimatedFinishTime);
        if (deltaTime > estimatedFinishTime) {
            KLog.d("KServo_isDone", () -> String.format("doneTimeMs: %.2f", deltaTime) + " TargetPosition: " + targetPosition + " Port: " + getPortNumber());
            lastPosition = servo.getPosition();
            return true;
        }
        return false;
    }


    public void setPosition(double position) {
        servo.setPosition(MathFunctions.clamp(position, minPos, maxPos));
        isReleased = false;
    }

    public boolean isCurrentPosEqualTo(double position) {
        return Math.abs(getServo().getPosition() - position) < 0.00001;
    }


    public double getTargetPosition() {
        return targetPosition;
    }

    public int getPortNumber() {
        return servo.getPortNumber();
    }

    public void setDirection(Servo.Direction direction) {
        servo.setDirection(direction);
    }

    public double getPosition() {
        return servo.getPosition();
    }

    public Servo getServo() {
        return servo;
    }

    public static double clampServoPos(double position) {
        return MathFunctions.clamp(position, 0, 1);
    }
}