package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

/**
 * Mecanum drive in the odometry frame, with the same signs as AdaptivePurePursuitAction:
 * positive vy and positive omega both speed up the front left wheel.
 */
public final class MecanumKinematics implements Kinematics {
    private final double leverArmMm;

    public MecanumKinematics(double wheelbaseMm, double trackWidthMm) {
        leverArmMm = (wheelbaseMm + trackWidthMm) / 2;
    }

    @Override
    public double[] toWheels(ChassisSpeeds robot) {
        double turn = leverArmMm * robot.omega;
        return new double[]{
                robot.vx + robot.vy + turn,
                robot.vx - robot.vy - turn,
                robot.vx - robot.vy + turn,
                robot.vx + robot.vy - turn};
    }

    @Override
    public ChassisSpeeds toChassis(double[] w) {
        return new ChassisSpeeds(
                (w[0] + w[1] + w[2] + w[3]) / 4,
                (w[0] - w[1] - w[2] + w[3]) / 4,
                (w[0] - w[1] + w[2] - w[3]) / (4 * leverArmMm));
    }
}
