package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

/**
 * A velocity or an acceleration of the whole robot, in inches and radians, per s or per s^2.
 * In the field frame vx and vy follow the field's axes. In the robot frame vx is forward and vy is
 * left. omega is counterclockwise positive in both.
 */
public final class ChassisSpeeds {
    public static final ChassisSpeeds ZERO = new ChassisSpeeds(0, 0, 0);

    public final double vx;
    public final double vy;
    public final double omega;

    public ChassisSpeeds(double vx, double vy, double omega) {
        this.vx = vx;
        this.vy = vy;
        this.omega = omega;
    }

    public ChassisSpeeds fieldToRobot(double heading) {
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        return new ChassisSpeeds(cos * vx + sin * vy, -sin * vx + cos * vy, omega);
    }

    public ChassisSpeeds robotToField(double heading) {
        return fieldToRobot(-heading);
    }

    public ChassisSpeeds plus(ChassisSpeeds other) {
        return new ChassisSpeeds(vx + other.vx, vy + other.vy, omega + other.omega);
    }

    public ChassisSpeeds minus(ChassisSpeeds other) {
        return new ChassisSpeeds(vx - other.vx, vy - other.vy, omega - other.omega);
    }

    public ChassisSpeeds times(double scale) {
        return new ChassisSpeeds(vx * scale, vy * scale, omega * scale);
    }

    /** How fast the robot moves, without the turning. */
    public double speed() {
        return Math.hypot(vx, vy);
    }

    @Override
    public String toString() {
        return String.format("(%.1f, %.1f, %.2f rad)", vx, vy, omega);
    }
}
