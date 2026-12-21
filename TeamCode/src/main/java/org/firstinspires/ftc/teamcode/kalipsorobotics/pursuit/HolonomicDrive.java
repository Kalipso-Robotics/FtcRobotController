package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.DriveTrain;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.ArrayList;
import java.util.List;

/**
 * The drive control loop: localizer, controller, feedforward, kinematics, motors.
 * Give it a goal with follow() or hold(), then call periodic() once per OpMode loop.
 * With no goal it leaves the motors alone, so TeleOp and other actions can drive.
 */
public final class HolonomicDrive {
    /** The four drive motors and the battery that powers them. */
    public interface Motors {
        double batteryVolts();

        void setPower(double fLeft, double fRight, double bLeft, double bRight);
    }

    private static final double DEFAULT_DT_S = 0.02;
    private static final double MIN_DT_S = 0.001;
    private static final double MAX_DT_S = 0.1;

    private final Localizer localizer;
    private final Kinematics kinematics;
    private final DriveFeedforward feedforward;
    private final Motors motors;
    private PurePursuitController controller;
    private boolean holdEnd;
    private boolean reachedGoal;
    private long lastNanos;

    public HolonomicDrive(Localizer localizer, Kinematics kinematics, DriveFeedforward feedforward, Motors motors) {
        this.localizer = localizer;
        this.kinematics = kinematics;
        this.feedforward = feedforward;
        this.motors = motors;
    }

    /** The drive for the real robot, with the constants in DriveConstants as they are now. */
    public static HolonomicDrive forRobot(DriveTrain driveTrain, HardwareMap hardwareMap) {
        return new HolonomicDrive(new OdometryLocalizer(), DriveConstants.kinematics(), DriveConstants.feedforward(),
                new Motors() {
                    @Override
                    public double batteryVolts() {
                        SharedData.refreshVoltage(hardwareMap);
                        return SharedData.getVoltage();
                    }

                    @Override
                    public void setPower(double fLeft, double fRight, double bLeft, double bRight) {
                        driveTrain.setPower(fLeft, fRight, bLeft, bRight);
                    }
                });
    }

    /** Drives from where the robot is now through the waypoints. */
    public void follow(List<Pose2d> waypoints, boolean holdEnd) {
        List<Pose2d> all = new ArrayList<>(waypoints);
        Pose2d start = localizer.pose();
        if (start.distanceTo(all.get(0)) > DriveConstants.POSITION_TOLERANCE_MM) {
            all.add(0, start);
        }
        follow(Path.fromWaypoints(all, feedforward, kinematics), holdEnd);
    }

    /** With holdEnd the drive keeps correcting at the end pose after atGoal() turns true, until stop(). */
    public void follow(Path path, boolean holdEnd) {
        controller = new PurePursuitController(path, feedforward, kinematics);
        this.holdEnd = holdEnd;
        reachedGoal = false;
        lastNanos = 0;
    }

    public void hold(Pose2d pose) {
        follow(Path.hold(pose), true);
    }

    public void stop() {
        controller = null;
        motors.setPower(0, 0, 0, 0);
    }

    /** True once the current goal has been reached. It stays true while the end pose is held. */
    public boolean atGoal() {
        return reachedGoal;
    }

    public void periodic() {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? DEFAULT_DT_S : (now - lastNanos) * 1e-9;
        if (dt < MIN_DT_S) {
            return;
        }
        lastNanos = now;
        periodic(Math.min(dt, MAX_DT_S));
    }

    public void periodic(double dtSeconds) {
        if (controller == null) {
            return;
        }
        Pose2d pose = localizer.pose();
        ChassisSpeeds fieldVelocity = localizer.fieldVelocity();
        PurePursuitController.Reference reference = controller.calculate(pose, fieldVelocity, dtSeconds);
        if (controller.atGoal()) {
            reachedGoal = true;
            if (!holdEnd) {
                KLog.d("Auto_Pursuit", () -> "event=goal " + pose);
                stop();
                return;
            }
        }

        ChassisSpeeds velocityError = reference.velocity.minus(fieldVelocity.fieldToRobot(pose.heading));
        double[] volts = feedforward.wheelVolts(kinematics, reference.velocity, reference.accel);
        double[] wheelError = kinematics.toWheels(velocityError);
        for (int i = 0; i < volts.length; i++) {
            volts[i] += DriveConstants.VELOCITY_KP * wheelError[i];
        }
        // A motor takes a power from -1 to 1, which is that share of the battery's volts.
        double battery = motors.batteryVolts();
        Kinematics.desaturate(volts, battery);
        motors.setPower(volts[0] / battery, volts[1] / battery, volts[2] / battery, volts[3] / battery);
        KLog.d("Auto_Pursuit", () -> String.format("%s vx=%.0f vy=%.0f omega=%.2f errVx=%.0f errVy=%.0f errOmega=%.2f",
                pose, reference.velocity.vx, reference.velocity.vy, reference.velocity.omega,
                velocityError.vx, velocityError.vy, velocityError.omega));
    }
}
