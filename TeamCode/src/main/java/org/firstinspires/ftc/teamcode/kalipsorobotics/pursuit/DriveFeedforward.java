package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

/**
 * The motor model V = kS*sgn(v) + kV*v + kA*a, with one set of constants per axis of motion.
 * Every constant is in volts per mm/s (or mm/s^2) of wheel rim speed, so the turn axis reads
 * in the same units as forward and strafe.
 */
public final class DriveFeedforward {
    private static final double KS_FADES_BELOW_MM_S = 50;

    public static final class Axis {
        public final double kS;
        public final double kV;
        public final double kA;

        public Axis(double kS, double kV, double kA) {
            this.kS = kS;
            this.kV = kV;
            this.kA = kA;
        }
    }

    private final Axis forward;
    private final Axis strafe;
    private final Axis turn;

    public DriveFeedforward(Axis forward, Axis strafe, Axis turn) {
        this.forward = forward;
        this.strafe = strafe;
        this.turn = turn;
    }

    /** Volts for each wheel to move at a robot-frame velocity and acceleration. */
    public double[] wheelVolts(Kinematics kinematics, ChassisSpeeds velocity, ChassisSpeeds accel) {
        return mix(kinematics, velocity, accel, true);
    }

    /** Fastest speed along a direction of motion (a robot-frame motion per unit of speed). */
    public double maxSpeed(Kinematics kinematics, ChassisSpeeds direction) {
        double voltsPerSpeed = Kinematics.maxAbs(mix(kinematics, direction, ChassisSpeeds.ZERO, false));
        return DriveConstants.SPEED_FRACTION * usableVolts() / voltsPerSpeed;
    }

    /** Acceleration still available along a direction at a speed: the lower of grip and spare volts. */
    public double maxAccel(Kinematics kinematics, ChassisSpeeds direction, double speed) {
        double voltsPerSpeed = Kinematics.maxAbs(mix(kinematics, direction, ChassisSpeeds.ZERO, false));
        double voltsPerAccel = Kinematics.maxAbs(mix(kinematics, ChassisSpeeds.ZERO, direction, false));
        double grip = DriveConstants.MAX_ACCEL_MM_S2 / Kinematics.maxAbs(kinematics.toWheels(direction));
        return Math.max(0, Math.min(grip, (usableVolts() - speed * voltsPerSpeed) / voltsPerAccel));
    }

    private double usableVolts() {
        return DriveConstants.NOMINAL_VOLTS - Math.max(forward.kS, Math.max(strafe.kS, turn.kS));
    }

    private double[] mix(Kinematics kinematics, ChassisSpeeds v, ChassisSpeeds a, boolean friction) {
        double[] volts = new double[4];
        Axis[] axes = {forward, strafe, turn};
        ChassisSpeeds[] vParts = split(v);
        ChassisSpeeds[] aParts = split(a);
        for (int axis = 0; axis < 3; axis++) {
            double[] wheelSpeed = kinematics.toWheels(vParts[axis]);
            double[] wheelAccel = kinematics.toWheels(aParts[axis]);
            for (int i = 0; i < 4; i++) {
                volts[i] += axes[axis].kV * wheelSpeed[i] + axes[axis].kA * wheelAccel[i];
                if (friction) {
                    volts[i] += axes[axis].kS * Math.max(-1, Math.min(1, wheelSpeed[i] / KS_FADES_BELOW_MM_S));
                }
            }
        }
        return volts;
    }

    private static ChassisSpeeds[] split(ChassisSpeeds s) {
        return new ChassisSpeeds[]{
                new ChassisSpeeds(s.vx, 0, 0), new ChassisSpeeds(0, s.vy, 0), new ChassisSpeeds(0, 0, s.omega)};
    }
}
