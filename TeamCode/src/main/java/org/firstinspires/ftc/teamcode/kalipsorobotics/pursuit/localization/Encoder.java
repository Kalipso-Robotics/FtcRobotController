package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** How far a dead wheel has rolled. Write your own for an encoder that is not in a motor port. */
@FunctionalInterface
public interface Encoder {
    /** Inches rolled since any fixed start. If a reading fails, return the last good one. */
    double inches();

    /**
     * An encoder plugged into a motor port.
     *
     * @param name the motor's name in the robot configuration
     * @param ticksPerInch negative if the ticks go down when the wheel rolls forward, or left
     */
    static Encoder of(HardwareMap hardwareMap, String name, double ticksPerInch) {
        if (ticksPerInch == 0) throw new IllegalArgumentException("ticksPerInch must not be 0");
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        return () -> {
            int ticks = motor.getCurrentPosition();
            // The SDK flips the ticks of a reversed motor, but the dead wheel is not reversed.
            return (motor.getDirection() == DcMotorSimple.Direction.REVERSE ? -ticks : ticks) / ticksPerInch;
        };
    }
}
