package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

/** Mecanum wheels with the rollers forming an X seen from above, the usual way to mount them. */
public final class MecanumKinematics implements Kinematics {
    private final double leverArm;

    /**
     * @param wheelbase distance between the front and back axles
     * @param trackWidth distance between the left and right wheels
     */
    public MecanumKinematics(double wheelbase, double trackWidth) {
        leverArm = (wheelbase + trackWidth) / 2;
    }

    @Override
    public double[] toWheels(ChassisSpeeds robot) {
        double turn = leverArm * robot.omega;
        return new double[]{
                robot.vx - robot.vy - turn,
                robot.vx + robot.vy + turn,
                robot.vx + robot.vy - turn,
                robot.vx - robot.vy + turn};
    }

    @Override
    public ChassisSpeeds toChassis(double[] w) {
        return new ChassisSpeeds(
                (w[0] + w[1] + w[2] + w[3]) / 4,
                (-w[0] + w[1] + w[2] - w[3]) / 4,
                (-w[0] + w[1] - w[2] + w[3]) / (4 * leverArm));
    }
}
