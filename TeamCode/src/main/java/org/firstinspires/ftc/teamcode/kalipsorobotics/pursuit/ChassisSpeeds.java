package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

/** A velocity or an acceleration of the whole robot: vx and vy in mm, omega in rad, per s or per s^2. */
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

    /** Field frame to robot frame: vx becomes forward, vy sideways. */
    public ChassisSpeeds fieldToRobot(double heading) {
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        return new ChassisSpeeds(cos * vx + sin * vy, -sin * vx + cos * vy, omega);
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

    public double speed() {
        return Math.hypot(vx, vy);
    }
}
