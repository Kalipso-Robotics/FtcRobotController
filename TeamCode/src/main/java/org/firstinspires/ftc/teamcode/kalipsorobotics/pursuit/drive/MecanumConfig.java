package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;

/**
 * The names, directions and spacing of a mecanum drivetrain's motors. Set each direction so that
 * positive power drives that wheel forward.
 */
public class MecanumConfig {
    public static class Motor {
        public String name;
        public Direction direction;

        Motor(String name, Direction direction) {
            this.name = name;
            this.direction = direction;
        }
    }

    public Motor frontLeft = new Motor("frontLeft", Direction.REVERSE);
    public Motor frontRight = new Motor("frontRight", Direction.FORWARD);
    public Motor backLeft = new Motor("backLeft", Direction.REVERSE);
    public Motor backRight = new Motor("backRight", Direction.FORWARD);
    /** Distance between the front and back axles, in inches. */
    public double wheelbase;
    /** Distance between the left and right wheels, in inches. */
    public double trackWidth;
    public ZeroPowerBehavior zeroPowerBehavior = ZeroPowerBehavior.BRAKE;

    /** @param name the motor's name in the robot configuration */
    public MecanumConfig frontLeft(String name, Direction direction) {
        frontLeft = new Motor(name, direction);
        return this;
    }

    public MecanumConfig frontRight(String name, Direction direction) {
        frontRight = new Motor(name, direction);
        return this;
    }

    public MecanumConfig backLeft(String name, Direction direction) {
        backLeft = new Motor(name, direction);
        return this;
    }

    public MecanumConfig backRight(String name, Direction direction) {
        backRight = new Motor(name, direction);
        return this;
    }

    /** Measured in inches between the centers of the wheels. */
    public MecanumConfig size(double wheelbase, double trackWidth) {
        this.wheelbase = wheelbase;
        this.trackWidth = trackWidth;
        return this;
    }

    public MecanumConfig whenStopped(ZeroPowerBehavior zeroPowerBehavior) {
        this.zeroPowerBehavior = zeroPowerBehavior;
        return this;
    }

    Motor[] motors() {
        return new Motor[]{frontLeft, frontRight, backLeft, backRight};
    }
}
