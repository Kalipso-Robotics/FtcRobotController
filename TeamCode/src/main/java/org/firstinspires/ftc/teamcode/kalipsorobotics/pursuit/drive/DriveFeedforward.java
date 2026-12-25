package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

/**
 * The motor model V = kS*sgn(v) + kV*v + kA*a, applied to each wheel, and the speeds and
 * accelerations it allows. The constants are for wheel rim speed and are the same for all wheels.
 */
final class DriveFeedforward {
    private final FollowerConfig config;
    private final Kinematics kinematics;

    DriveFeedforward(FollowerConfig config, Kinematics kinematics) {
        this.config = config;
        this.kinematics = kinematics;
    }

    /** Volts for each wheel to move at a robot-frame velocity and acceleration. */
    double[] wheelVolts(ChassisSpeeds velocity, ChassisSpeeds accel) {
        double[] speed = kinematics.toWheels(velocity);
        double[] volts = kinematics.toWheels(accel);
        for (int i = 0; i < volts.length; i++) {
            double friction = config.kS * Math.max(-1, Math.min(1, speed[i] / config.frictionFadeSpeed));
            volts[i] = friction + config.kV * speed[i] + config.kA * volts[i];
        }
        return volts;
    }

    /** Fastest speed along a direction of motion (a robot-frame motion per unit of speed). */
    double maxSpeed(ChassisSpeeds direction) {
        return config.speedFraction * usableVolts() / (config.kV * wheelSpeedPerSpeed(direction));
    }

    /** Acceleration still available along a direction at a speed: the lower of grip and spare volts. */
    double maxAccel(ChassisSpeeds direction, double speed) {
        double wheels = wheelSpeedPerSpeed(direction);
        double spareVolts = usableVolts() - config.kV * wheels * speed;
        return Math.max(0, Math.min(config.maxAccel, spareVolts / config.kA) / wheels);
    }

    /** kP times the error, but never faster than the robot can brake from at maxDecel. */
    static double approachSpeed(double error, double kP, double maxDecel) {
        double distance = Math.abs(error);
        double brakingStartsAt = maxDecel / (kP * kP);
        double speedLostToBlend = maxDecel / kP;
        double speed = distance <= brakingStartsAt
                ? kP * distance
                : Math.sqrt(2 * maxDecel * distance - speedLostToBlend * speedLostToBlend);
        return Math.copySign(speed, error);
    }

    private double wheelSpeedPerSpeed(ChassisSpeeds direction) {
        return Kinematics.maxAbs(kinematics.toWheels(direction));
    }

    private double usableVolts() {
        return config.nominalVolts - config.kS;
    }
}
