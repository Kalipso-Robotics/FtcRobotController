package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization;

import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.ChassisSpeeds;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Heading;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.time.Clock;

/**
 * A localizer around a sensor that tracks its own pose. To support another sensor, extend this and
 * pass every good reading to track() from update().
 *
 * <p>The pose moves by as much as the sensor's own pose changes. So it does not matter where the
 * sensor started, and setPose never has to wait for the sensor to accept a new position.
 */
public abstract class SensorLocalizer implements Localizer {
    /** One step of q inches in the readings moves the velocity by at most q / SMOOTHING_S. */
    private static final double SMOOTHING_S = 0.015;
    private static final long PAUSED_NANOS = 500_000_000L;
    private static final long LOST_NANOS = 100_000_000L;
    private static final ChassisSpeeds UNKNOWN = new ChassisSpeeds(Double.NaN, Double.NaN, Double.NaN);

    private final Clock clock;
    private Pose2d pose = new Pose2d(0, 0, 0);
    private ChassisSpeeds velocity = ChassisSpeeds.ZERO;
    private Pose2d lastReading;
    private long lastNanos;

    protected SensorLocalizer() {
        this(Clock.SYSTEM);
    }

    SensorLocalizer(Clock clock) {
        this.clock = clock;
    }

    /**
     * Moves the robot by the change since the last reading, in inches and radians. The velocity
     * comes from the same change, smoothed so that it runs about 15 ms late. Skip a bad reading by
     * not calling this. The next good one makes up for it.
     */
    protected final void track(Pose2d reading) {
        double dt = (clock.nanoTime() - lastNanos) * 1e-9;
        ChassisSpeeds step = follow(reading);
        velocity = velocity.plus(step.minus(velocity.times(dt)).times(1 / (SMOOTHING_S + dt)));
    }

    /** The same for a sensor that measures its velocity, along the axes its pose is in. */
    protected final void track(Pose2d reading, ChassisSpeeds sensorVelocity) {
        follow(reading);
        velocity = sensorVelocity.robotToField(pose.heading - reading.heading);
    }

    /** Call this while the sensor starts or resets. The pose waits for the next reading, and the velocity is NaN until then. */
    protected final void restart() {
        lastReading = null;
        velocity = UNKNOWN;
    }

    private ChassisSpeeds follow(Pose2d reading) {
        ChassisSpeeds step = ChassisSpeeds.ZERO;
        if (lastReading != null) {
            step = new ChassisSpeeds(reading.x - lastReading.x, reading.y - lastReading.y,
                    Heading.turn(lastReading.heading, reading.heading))
                    .robotToField(pose.heading - lastReading.heading);
            pose = new Pose2d(pose.x + step.vx, pose.y + step.vy, pose.heading + step.omega);
        } else {
            velocity = ChassisSpeeds.ZERO;
        }
        lastReading = reading;
        lastNanos = clock.nanoTime();
        return step;
    }

    @Override
    public final Pose2d pose() {
        return pose;
    }

    /** NaN after a tenth of a second without a good reading. */
    @Override
    public final ChassisSpeeds fieldVelocity() {
        return clock.nanoTime() - lastNanos > LOST_NANOS ? UNKNOWN : velocity;
    }

    /**
     * Says where the robot was at the last update(). What it has driven since then still counts, so
     * a camera may correct the pose every loop. After half a second without an update() that motion
     * is dropped, because the robot may have been carried.
     */
    @Override
    public final void setPose(Pose2d pose) {
        if (clock.nanoTime() - lastNanos > PAUSED_NANOS) restart();
        velocity = velocity.robotToField(pose.heading - this.pose.heading);
        this.pose = pose;
    }
}
