package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.time.Clock;

import java.util.ArrayList;
import java.util.List;

/**
 * A mecanum drivetrain on the robot. It never resets the motors' encoders, because dead wheels are
 * often plugged into the drive motors' ports.
 */
public final class Mecanum implements Drivetrain {
    /** Every reading costs one more command to the hub, and the voltage changes slowly. */
    private static final long BATTERY_READ_NANOS = 500_000_000L;

    private final DcMotor[] motors = new DcMotor[4];
    private final HardwareMap hardwareMap;
    private final MecanumConfig config;
    private final Kinematics kinematics;
    private double batteryVolts = 12;
    private Long batteryReadNanos;

    public Mecanum(HardwareMap hardwareMap, MecanumConfig config) {
        if (!(config.wheelbase > 0 && config.trackWidth > 0)) {
            throw new IllegalArgumentException("Set the wheelbase and track width with MecanumConfig.size()");
        }
        this.hardwareMap = hardwareMap;
        this.config = config;
        kinematics = new MecanumKinematics(config.wheelbase, config.trackWidth);

        List<String> missing = new ArrayList<>();
        MecanumConfig.Motor[] wanted = config.motors();
        for (int i = 0; i < motors.length; i++) {
            motors[i] = hardwareMap.tryGet(DcMotor.class, wanted[i].name);
            if (motors[i] == null) missing.add(wanted[i].name);
        }
        if (!missing.isEmpty()) {
            throw new IllegalArgumentException("The robot configuration has no motor named " + missing
                    + ". Its motors are " + hardwareMap.getAllNames(DcMotor.class));
        }
        for (int i = 0; i < motors.length; i++) {
            motors[i].setDirection(wanted[i].direction);
            motors[i].setZeroPowerBehavior(config.stopInAuto);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    @Override
    public Kinematics kinematics() {
        return kinematics;
    }

    @Override
    public void setPowers(double[] wheels) {
        for (int i = 0; i < motors.length; i++) motors[i].setPower(wheels[i]);
    }

    @Override
    public void startTeleOp() {
        for (DcMotor motor : motors) motor.setZeroPowerBehavior(config.stopInTeleOp);
    }

    /** The battery's voltage, read at most twice a second. */
    @Override
    public double batteryVolts() {
        long now = Clock.SYSTEM.nanoTime();
        if (batteryReadNanos == null || now - batteryReadNanos > BATTERY_READ_NANOS) {
            batteryReadNanos = now;
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                double volts = sensor.getVoltage();
                if (volts > 0) {
                    batteryVolts = volts;
                    break;
                }
            }
        }
        return batteryVolts;
    }
}
