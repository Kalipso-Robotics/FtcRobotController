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

    /** Speed along a direction of motion (a robot-frame motion per unit of speed) at full power. */
    double topSpeed(ChassisSpeeds direction, double volts) {
        return (volts - config.kS) / (config.kV * wheelSpeedPerSpeed(direction));
    }

    /** How much of a velocity, from 0 to 1, the motors can add to a motion that comes first. */
    double shareLeft(ChassisSpeeds velocity, ChassisSpeeds first, ChassisSpeeds firstAccel,
                     ChassisSpeeds firstError, double volts) {
        double[] firstVolts = kinematics.toWheels(first.times(config.kV)
                .plus(firstAccel.times(config.kA)).plus(firstError.times(config.velocityKp)));
        double[] wanted = kinematics.toWheels(velocity.times(config.kV));
        double share = 1;
        for (int i = 0; i < wanted.length; i++) {
            double left = Math.max(0, volts - config.kS - Math.abs(firstVolts[i]));
            if (Math.abs(wanted[i]) > left) share = Math.min(share, left / Math.abs(wanted[i]));
        }
        return share;
    }

    /** Fastest speed a path may plan along a direction. */
    double maxSpeed(ChassisSpeeds direction) {
        return config.speedFraction * topSpeed(direction, config.nominalVolts);
    }

    /** Acceleration still available along a direction at a speed: the lower of grip and spare volts. */
    double maxAccel(ChassisSpeeds direction, double speed) {
        double wheels = wheelSpeedPerSpeed(direction);
        double spareVolts = config.nominalVolts - config.kS - config.kV * wheels * speed;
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
}
