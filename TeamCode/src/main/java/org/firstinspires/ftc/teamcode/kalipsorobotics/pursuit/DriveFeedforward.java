package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

/**
 * The motor model V = kS*sgn(v) + kV*v + kA*a, applied to each wheel. The constants are in
 * volts per mm/s (or mm/s^2) of wheel rim speed and are the same for all four wheels.
 * A motor power is these volts divided by the battery's volts, and cannot pass 1.
 */
public final class DriveFeedforward {
    private static final double KS_FADES_BELOW_MM_S = 50;

    public final double kS;
    public final double kV;
    public final double kA;

    public DriveFeedforward(double kS, double kV, double kA) {
        this.kS = kS;
        this.kV = kV;
        this.kA = kA;
    }

    /** Volts for each wheel to move at a robot-frame velocity and acceleration. */
    public double[] wheelVolts(Kinematics kinematics, ChassisSpeeds velocity, ChassisSpeeds accel) {
        double[] speed = kinematics.toWheels(velocity);
        double[] volts = kinematics.toWheels(accel);
        for (int i = 0; i < volts.length; i++) {
            double friction = kS * Math.max(-1, Math.min(1, speed[i] / KS_FADES_BELOW_MM_S));
            volts[i] = friction + kV * speed[i] + kA * volts[i];
        }
        return volts;
    }

    /** Fastest speed along a direction of motion (a robot-frame motion per unit of speed). */
    public double maxSpeed(Kinematics kinematics, ChassisSpeeds direction) {
        double wheelSpeedPerSpeed = Kinematics.maxAbs(kinematics.toWheels(direction));
        return DriveConstants.SPEED_FRACTION * usableVolts() / (kV * wheelSpeedPerSpeed);
    }

    /** Acceleration still available along a direction at a speed: the lower of grip and spare volts. */
    public double maxAccel(Kinematics kinematics, ChassisSpeeds direction, double speed) {
        double wheelSpeedPerSpeed = Kinematics.maxAbs(kinematics.toWheels(direction));
        double spareVolts = usableVolts() - kV * wheelSpeedPerSpeed * speed;
        return Math.max(0, Math.min(DriveConstants.MAX_ACCEL_MM_S2, spareVolts / kA) / wheelSpeedPerSpeed);
    }

    private double usableVolts() {
        return DriveConstants.NOMINAL_VOLTS - kS;
    }
}
