package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive;

/**
 * Every number the follower is tuned with, in inches, seconds, volts and radians unless the name
 * says otherwise. The fields are read every loop, so a dashboard can change them while the robot
 * drives. A path's speeds are planned when {@link Follower#follow} is called, so a new limit
 * applies from the next path.
 */
public class FollowerConfig {
    /** Volts to overcome friction. Measure kS, kV and kA with {@link FeedforwardFit}, never by hand. */
    public double kS;
    /** Volts per in/s of wheel speed. */
    public double kV;
    /** Volts per in/s^2 of wheel acceleration. */
    public double kA;

    /** How far along the path the robot aims. Smaller tracks tighter, larger is smoother. */
    public double lookahead = 6;
    /** Fastest the robot drives along a path. The motors may limit it to less. */
    public double maxSpeed = 60;
    /** Grip limit: the most the wheels may accelerate, brake or corner. Raise it until they slip. */
    public double maxAccel = 60;

    /**
     * How close to the end pose counts as arrived. The robot must also be slower than positionKp
     * times this, so a loose tolerance lets it arrive while it still moves.
     */
    public double positionTolerance = 2;
    public double headingToleranceDegrees = 5;
    /** A path that takes longer than this gives up. */
    public double timeoutSeconds = 15;

    /** Volts added per in/s the wheels are off their target speed. Lower it if the robot buzzes. */
    public double velocityKp = 0.2;
    /** Speed toward the end pose, in in/s per inch away from it. Lower it if the robot overshoots the end. */
    public double positionKp = 5;
    /** Turn rate, in rad/s per rad of heading error. Lower it if the heading wobbles. */
    public double headingKp = 5;

    /** Share of the motors' top speed a path may plan for. The rest is headroom for corrections. */
    public double speedFraction = 0.8;
    /** Battery voltage a path plans for. */
    public double nominalVolts = 12;
    /** Wheel speed below which kS fades out, so the motors do not chatter at a standstill. */
    public double frictionFadeSpeed = 2;

    public FollowerConfig(double kS, double kV, double kA) {
        this.kS = kS;
        this.kV = kV;
        this.kA = kA;
        check();
    }

    /** Throws and names the first value the follower cannot drive with. */
    void check() {
        String problem = problem();
        if (problem != null) throw new IllegalArgumentException("FollowerConfig: " + problem);
    }

    /** Names the first value the follower cannot drive with, or returns null. */
    String problem() {
        // Written as !(x > 0) because every comparison with NaN is false.
        if (!(kS >= 0)) return "kS must be 0 or more, but is " + kS;
        if (!(velocityKp >= 0)) return "velocityKp must be 0 or more, but is " + velocityKp;
        if (!(speedFraction <= 1)) return "speedFraction must be 1 or less, but is " + speedFraction;
        if (!(nominalVolts > kS)) return "nominalVolts must be more than kS, but is " + nominalVolts;
        String[] names = {"kV", "kA", "lookahead", "maxSpeed", "maxAccel", "positionTolerance",
                "headingToleranceDegrees", "positionKp", "headingKp", "speedFraction", "frictionFadeSpeed"};
        double[] values = {kV, kA, lookahead, maxSpeed, maxAccel, positionTolerance,
                headingToleranceDegrees, positionKp, headingKp, speedFraction, frictionFadeSpeed};
        for (int i = 0; i < values.length; i++) {
            if (!(values[i] > 0)) return names[i] + " must be more than 0, but is " + values[i];
        }
        return null;
    }
}
