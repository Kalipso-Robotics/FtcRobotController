package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

/** A mecanum robot whose three axes each obey the motor model, driven by HolonomicDrive in tests. */
final class SimRobot implements Localizer, HolonomicDrive.Motors {
    static final double DT = 0.02;
    static final double LEVER_ARM_MM = 250;
    static final DriveFeedforward.Axis FORWARD = new DriveFeedforward.Axis(0.6, 0.0038, 0.0008);
    static final DriveFeedforward.Axis STRAFE = new DriveFeedforward.Axis(0.9, 0.0046, 0.0010);
    static final DriveFeedforward.Axis TURN = new DriveFeedforward.Axis(0.7, 0.0040, 0.0008);

    final Kinematics kinematics = new MecanumKinematics(LEVER_ARM_MM, LEVER_ARM_MM);
    final HolonomicDrive drive;
    double x;
    double y;
    double heading;
    /** Robot-frame speed of each axis at the wheel rim: forward, strafe, turn. */
    final double[] rim = new double[3];
    private double[] power = new double[4];

    SimRobot(DriveFeedforward model) {
        drive = new HolonomicDrive(this, kinematics, model, this);
    }

    SimRobot() {
        this(new DriveFeedforward(FORWARD, STRAFE, TURN));
    }

    void step() {
        drive.periodic(DT);
        ChassisSpeeds volts = kinematics.toChassis(power).times(batteryVolts());
        double[] axisVolts = {volts.vx, volts.vy, volts.omega * LEVER_ARM_MM};
        DriveFeedforward.Axis[] axes = {FORWARD, STRAFE, TURN};
        int substeps = 20;
        for (int s = 0; s < substeps; s++) {
            for (int i = 0; i < 3; i++) {
                double drag = axes[i].kS * Math.signum(rim[i]);
                if (rim[i] == 0) {
                    drag = Math.max(-axes[i].kS, Math.min(axes[i].kS, axisVolts[i]));
                }
                double before = rim[i];
                rim[i] += (axisVolts[i] - drag - axes[i].kV * rim[i]) / axes[i].kA * DT / substeps;
                if (before * rim[i] < 0 && Math.abs(axisVolts[i]) <= axes[i].kS) {
                    rim[i] = 0;
                }
            }
            double omega = rim[2] / LEVER_ARM_MM;
            x += (Math.cos(heading) * rim[0] - Math.sin(heading) * rim[1]) * DT / substeps;
            y += (Math.sin(heading) * rim[0] + Math.cos(heading) * rim[1]) * DT / substeps;
            heading += omega * DT / substeps;
        }
    }

    /** Steps until the drive reports its goal. Returns the seconds taken, or -1 after maxSeconds. */
    double runToGoal(double maxSeconds) {
        for (double t = 0; t < maxSeconds; t += DT) {
            step();
            if (drive.atGoal()) {
                return t;
            }
        }
        return -1;
    }

    @Override
    public Pose2d pose() {
        return new Pose2d(x, y, heading);
    }

    @Override
    public ChassisSpeeds fieldVelocity() {
        return new ChassisSpeeds(
                Math.cos(heading) * rim[0] - Math.sin(heading) * rim[1],
                Math.sin(heading) * rim[0] + Math.cos(heading) * rim[1],
                rim[2] / LEVER_ARM_MM);
    }

    @Override
    public double batteryVolts() {
        return 12;
    }

    @Override
    public void setPower(double fLeft, double fRight, double bLeft, double bRight) {
        power = new double[]{fLeft, fRight, bLeft, bRight};
    }
}
