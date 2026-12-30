package org.firstinspires.ftc.teamcode.kalipsorobotics.localization.odometry;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OctoConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.filters.HeadingVote;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;

/**
 * The robot's odometry method: x/y from the three wheel pods, heading from the OctoQuad gyro, or
 * from the hub IMU while {@link HeadingVote} finds the OctoQuad's outvoted. OctoQuadOdo drives with it and
 * OdometryComparer compares it with the others. It gives steps, not a pose: the caller adds them to its
 * own pose, so a rezero needs nothing here. Headings are clockwise positive. No hardware.
 */
public final class WheelAndHeadingVote {

    /** Hub IMU over-reads rotation by 3.2%: hub yaw / octo heading fit 1.0321 and 1.0317 in the
     *  2026-10-03 laps (pods agree with octo within 0.3%). Measured, not tuned. Re-fit from hub_yaw. */
    public static final double HUB_IMU_HEADING_SCALAR = 1.032;

    private static final double SIGN = OctoConfig.MIRROR_BOARD_FRAME ? -1.0 : 1.0;
    private static final double TRACK = OctoConfig.TRACK_WIDTH_MM;
    /** Right parallel pod's distance to the RIGHT of the tracking centre. */
    public static final double RIGHT_POD = -SIGN * OctoConfig.TCP_OFFSET_MM_Y;
    /** Perpendicular pod's distance FORWARD of the tracking centre. */
    public static final double PERP_FWD = -OctoConfig.TCP_OFFSET_MM_X;

    private final HeadingVote vote = new HeadingVote();
    private boolean seeded, hubSeeded;
    private int prevX, prevY, prevX2;
    private double prevOctoRaw, prevHubRaw;
    private double sumOcto, sumHub, sumPod;

    // The last step. Pod distances in mm, heading changes in rad.
    private double dRight, dLeft, dBack, dOcto, dHub, dPod;

    /** Forget everything: the next valid sample only seeds. */
    public void reset() {
        seeded = false;
        restartHub();
    }

    /** For a new OpMode, which may have reset the hub's yaw. The pods and the OctoQuad gyro carry on. */
    public void restartHub() {
        hubSeeded = false;
        vote.clear();
    }

    /**
     * One board read; pods and octo are the same read, hub is this tick's or EMPTY.
     * @return true when there is a new step. False on an invalid read (the next valid one catches up)
     *         and on the first valid one, which only seeds.
     */
    public boolean update(RawSensors.PodCounts pods, RawSensors.OctoImu octo, RawSensors.HubImu hub) {
        if (!pods.valid || !octo.valid) return false;
        double octoRaw = SIGN * octo.headingRad;
        boolean step = seeded;
        if (step) {
            // Subtract as ints, convert in double (int / float would be float division).
            dRight = (pods.x - prevX) / (double) OctoConfig.COUNTS_PER_MM_X;
            dLeft = (pods.x2 - prevX2) / (double) OctoConfig.COUNTS_PER_MM_X2;
            dBack = SIGN * (pods.y - prevY) / (double) OctoConfig.COUNTS_PER_MM_Y;
            dPod = MathFunctions.angleWrapRad((dLeft - dRight) / TRACK);
            dOcto = MathFunctions.angleWrapRad(octoRaw - prevOctoRaw);
            dHub = 0;
            if (hub.valid && hubSeeded) {
                dHub = MathFunctions.angleWrapRad(-hub.yawRad - prevHubRaw) / HUB_IMU_HEADING_SCALAR;
                prevHubRaw = -hub.yawRad;
            }
            sumOcto += dOcto;
            sumHub += dHub;
            sumPod += dPod;
            // hubSeeded is still last tick's value here, so it is true exactly when dHub was taken.
            vote.choose(pods.tNanos, sumOcto, sumHub, hub.valid && hubSeeded, sumPod);
        } else {
            hubSeeded = false;
        }
        prevX = pods.x;
        prevY = pods.y;
        prevX2 = pods.x2;
        prevOctoRaw = octoRaw;
        seeded = true;
        if (hub.valid && !hubSeeded) { // held while invalid: the next valid read catches up
            prevHubRaw = -hub.yawRad;
            hubSeeded = true;
        }
        return step;
    }

    /** Whose heading the last step used: 'o' OctoQuad, 'h' hub. */
    public char source() { return vote.src(); }

    public double dOcto() { return dOcto; }
    public double dHub() { return dHub; }
    public double dPod() { return dPod; }

    /** The voted heading change of the last step. */
    public double dTheta() {
        return vote.src() == 'h' ? dHub : dOcto;
    }

    /** The last step's {forward, right} mm in the robot frame before it, if the robot turned by dTheta. */
    public double[] move(double dTheta) {
        return move(dRight, dLeft, dBack, dTheta);
    }

    /**
     * Pod velocities the board measured itself (counts per VELOCITY_INTERVAL_MS) -> {forward, right, turn} in the robot
     * frame, mm/ms and rad/ms, clockwise positive. Does not depend on how often the board is read.
     */
    public static double[] velocity(int right, int back, int left) {
        double dRight = right / (double) OctoConfig.COUNTS_PER_MM_X;
        double dLeft = left / (double) OctoConfig.COUNTS_PER_MM_X2;
        double dBack = SIGN * back / (double) OctoConfig.COUNTS_PER_MM_Y;
        double dTheta = (dLeft - dRight) / TRACK;
        double[] move = move(dRight, dLeft, dBack, dTheta);
        double ms = OctoConfig.VELOCITY_INTERVAL_MS;
        return new double[]{move[0] / ms, move[1] / ms, dTheta / ms};
    }

    /** Pod distances in mm -> {forward, right} mm. Last year's arc math (DriveEncoderOdo). */
    public static double[] move(double dRight, double dLeft, double dBack, double dTheta) {
        // Forward motion of the tracking centre: each pod weighted by its distance from the other.
        double dx = ((TRACK - RIGHT_POD) * dRight + RIGHT_POD * dLeft) / TRACK;
        double dy = dBack - PERP_FWD * dTheta;
        if (Math.abs(dTheta) < 1e-4) return new double[]{dx, dy};
        double forwardRadius = dx / dTheta, strafeRadius = dy / dTheta; // linearToArcDelta
        double sin = Math.sin(dTheta), cos = Math.cos(dTheta);
        return new double[]{forwardRadius * sin - strafeRadius * (1 - cos),
                strafeRadius * sin + forwardRadius * (1 - cos)};
    }
}
