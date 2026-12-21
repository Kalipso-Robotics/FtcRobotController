package org.firstinspires.ftc.teamcode.kalipsorobotics.navigation;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;

/**
 * The output stage AdaptivePurePursuitAction uses when PurePursuitConfig.USE_VECTOR_BRAKING is on: how fast the robot
 * may go this close to a stop, and the wheel powers that drive it there. Pure math, no hardware, so
 * PurePursuitBrakingTest checks it at the desk and against the sim drivetrain.
 *
 * Pattern source: test/KfSweep.java (pure logic with a desk test) and the static helpers in PurePursuitConfig.
 *
 * Units: mm, mm/s, mm/s^2, rad. Field frame in, wheel powers out.
 */
public final class PurePursuitBraking {

    private PurePursuitBraking() {}

    /**
     * Fastest speed (mm/s) that still stops in distMm when braking at accel (mm/s^2).
     * Far out it is sqrt(2 * accel * d), shifted so it meets the line kPPos * d (1/s) with the same value and slope at
     * d = accel / kPPos^2. Inside that distance the speed falls off linearly instead of along the sqrt, whose infinite
     * slope at the target makes the robot hunt.
     */
    public static double speedCap(double distMm, double kPPos, double accel) {
        double d = Math.max(0, distMm);
        double linearRangeMm = accel / (kPPos * kPPos);
        return d <= linearRangeMm ? kPPos * d : Math.sqrt(2 * accel * (d - linearRangeMm / 2));
    }

    /**
     * Wheel powers {fL, fR, bL, bR}, the order of DriveTrain.setPower, that drive at speed (mm/s) along the field unit
     * vector (dirX, dirY) while accelerating at accel (mm/s^2).
     * velX, velY are the robot's measured field velocity (mm/s). The feedback acts on the velocity vector, so it brakes a
     * robot faster than the target and pushes back against sideways drift.
     * turnPower is added to the left wheels and taken from the right. addStatic adds the per-axis static power that
     * gets a stopped robot moving; leave it off inside the stop deadband.
     */
    public static double[] wheelPowers(double dirX, double dirY, double speed, double accel,
                                       double velX, double velY, double robotTheta, double turnPower, boolean addStatic) {
        double targetVelX = dirX * speed;
        double targetVelY = dirY * speed;
        double cmdX = targetVelX * PurePursuitConfig.K_V + (targetVelX - velX) * PurePursuitConfig.K_P
                + dirX * PurePursuitConfig.K_A * accel;
        double cmdY = targetVelY * PurePursuitConfig.K_V + (targetVelY - velY) * PurePursuitConfig.K_P
                + dirY * PurePursuitConfig.K_A * accel;

        // Same field -> robot rotation as AdaptivePurePursuitAction.targetPosition.
        double cos = Math.cos(robotTheta);
        double sin = Math.sin(robotTheta);
        double x = cos * cmdX + sin * cmdY;
        double y = (-sin * cmdX + cos * cmdY) * PurePursuitConfig.STRAFE_GAIN;

        if (addStatic) {
            // K_S_STRAFE is measured as raw strafe power, so it is added after STRAFE_GAIN, not scaled by it.
            x += (cos * dirX + sin * dirY) * PurePursuitConfig.K_S_FORWARD;
            y += (-sin * dirX + cos * dirY) * PurePursuitConfig.K_S_STRAFE;
        }

        double fL = x + y + turnPower;
        double bL = x - y + turnPower;
        double fR = x - y - turnPower;
        double bR = x + y - turnPower;

        double scale = Math.max(1, MathFunctions.maxAbsValueDouble(fL, fR, bL, bR));
        return new double[]{fL / scale, fR / scale, bL / scale, bR / scale};
    }
}
