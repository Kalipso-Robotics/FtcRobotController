package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

/** Maps between robot-frame motion and the four wheels, ordered fLeft, fRight, bLeft, bRight. */
public interface Kinematics {
    /** Inverse kinematics: the rim speed of each wheel, in mm/s, for a robot-frame motion. */
    double[] toWheels(ChassisSpeeds robot);

    /** Forward kinematics: the robot-frame motion that four wheel rim speeds produce. */
    ChassisSpeeds toChassis(double[] wheels);

    /** Scales all wheels by one factor so the largest is within max, which keeps the direction of motion. */
    static void desaturate(double[] wheels, double max) {
        double largest = maxAbs(wheels);
        if (largest > max) {
            for (int i = 0; i < wheels.length; i++) {
                wheels[i] *= max / largest;
            }
        }
    }

    static double maxAbs(double[] wheels) {
        double largest = 0;
        for (double wheel : wheels) {
            largest = Math.max(largest, Math.abs(wheel));
        }
        return largest;
    }
}
