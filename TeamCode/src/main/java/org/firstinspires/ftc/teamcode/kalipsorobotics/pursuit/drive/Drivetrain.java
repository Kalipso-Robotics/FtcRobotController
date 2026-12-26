package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

/** The drive motors, the battery that powers them, and how the wheels move the robot. */
public interface Drivetrain {
    Kinematics kinematics();

    /** Sets each wheel's power, from -1 to 1, in the order {@link #kinematics()} uses. */
    void setPowers(double[] wheels);

    /** About 12. The follower assumes its config's nominalVolts if this is below 6. */
    double batteryVolts();

    /** Called each time the sticks start to drive, for motors that brake in TeleOp and coast in auto. */
    default void startTeleOp() {}
}
