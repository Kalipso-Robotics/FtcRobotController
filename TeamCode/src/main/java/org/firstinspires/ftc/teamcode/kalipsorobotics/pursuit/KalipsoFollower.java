package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.Follower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.Mecanum;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

/** Builds the path follower for our robot. */
public final class KalipsoFollower {
    static final String TAG = "Auto_Pursuit";

    private KalipsoFollower() {}

    public static Follower create(HardwareMap hardwareMap) {
        Follower follower = new Follower(
                new OdometryLocalizer(), new Mecanum(hardwareMap, DriveConstants.DRIVE), DriveConstants.FOLLOWER);
        follower.onLoop(f -> {
            SharedData.refreshVoltage(hardwareMap); // KMotor compensates the intake and flywheel with it
            if (f.isBusy() || f.isHolding()) {
                KLog.d(TAG, () -> describe(f));
            }
        });
        return follower;
    }

    /** In our frame and in mm: the pose, the robot-frame target velocity, and target minus measured. */
    static String describe(Follower follower) {
        ChassisSpeeds target = KalipsoFrame.velocityToKalipso(follower.targetVelocity());
        ChassisSpeeds error = KalipsoFrame.velocityToKalipso(follower.velocityError());
        return String.format("%s vx=%.0f vy=%.0f omega=%.2f errVx=%.0f errVy=%.0f errOmega=%.2f",
                describe(KalipsoFrame.toKalipso(follower.pose())), target.vx, target.vy, target.omega, error.vx, error.vy, error.omega);
    }

    /** The pose as the Auto_Pursuit lines print it. */
    public static String describe(Position pose) {
        return String.format("x=%.1f y=%.1f headingDeg=%.1f", pose.getX(), pose.getY(), Math.toDegrees(pose.getTheta()));
    }
}
