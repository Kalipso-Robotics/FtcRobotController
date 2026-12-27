package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.drive.Follower;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Path;
import org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path.Pose2d;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;

/**
 * Follows a path as an Action, used like AdaptivePurePursuitAction: add points, then update.
 * It is done when the robot reaches the end pose or the timeout passes. With setHoldEnd(true)
 * the robot keeps holding the end pose after that, as long as the OpMode loop calls
 * follower.periodic(), because a finished Action is never updated again.
 */
public class FollowPathAction extends Action {
    private final Follower follower;
    private final List<Pose2d> waypoints = new ArrayList<>();
    private Function<Pose2d, Path> path = this::throughWaypoints;
    private boolean holdEnd;
    private double timeoutMs = DriveConstants.FOLLOWER.timeoutSeconds * 1000;
    private double speedScale = 1;
    private boolean started;
    private boolean arrived;

    public FollowPathAction(Follower follower) {
        this.follower = follower;
    }

    public FollowPathAction addPoint(double xMm, double yMm, double headingDeg) {
        waypoints.add(KalipsoFrame.toPedro(xMm, yMm, Math.toRadians(headingDeg)));
        return this;
    }

    /**
     * Follows this path instead of the points, for example one with curves. When the action starts
     * it calls the function with the robot's pose to get the path. Both use the path follower's
     * coordinates, so convert our poses with KalipsoFrame.
     */
    public FollowPathAction setPath(Function<Pose2d, Path> path) {
        this.path = path;
        return this;
    }

    public FollowPathAction setHoldEnd(boolean holdEnd) {
        this.holdEnd = holdEnd;
        return this;
    }

    public FollowPathAction setTimeoutMs(double timeoutMs) {
        this.timeoutMs = timeoutMs;
        return this;
    }

    /** Limits this path's speed: 0.5 = half of the usual top speed. Other paths keep theirs. */
    public FollowPathAction setSpeedScale(double speedScale) {
        this.speedScale = speedScale;
        return this;
    }

    /** True once the robot has reached the end pose. After a timeout the action is done, but this stays false. */
    public boolean arrived() {
        return arrived;
    }

    @Override
    protected void update() {
        // Every path shares these limits, so they are only lower while this path is being updated.
        double usualFraction = DriveConstants.FOLLOWER.speedFraction;
        double usualMaxSpeed = DriveConstants.FOLLOWER.maxSpeed;
        DriveConstants.FOLLOWER.speedFraction = usualFraction * speedScale;
        DriveConstants.FOLLOWER.maxSpeed = usualMaxSpeed * speedScale;
        try {
            followPath();
        } finally {
            DriveConstants.FOLLOWER.speedFraction = usualFraction;
            DriveConstants.FOLLOWER.maxSpeed = usualMaxSpeed;
        }
    }

    private void followPath() {
        if (!started) {
            started = true;
            // follower.pose() can be old, because nothing calls periodic() between two paths.
            Pose2d robot = KalipsoFrame.toPedro(SharedData.getOdometryWheelIMUPosition());
            follower.follow(path.apply(robot), holdEnd, timeoutMs / 1000);
        }
        follower.periodic();
        isDone = follower.isFinished();
        arrived = follower.status() == Follower.Status.ARRIVED;
        if (arrived && !holdEnd) {
            KLog.d(KalipsoFollower.TAG, () -> "event=goal " + KalipsoFollower.describe(KalipsoFrame.toKalipso(follower.pose())));
        } else if (follower.status() == Follower.Status.TIMED_OUT) {
            KLog.d(KalipsoFollower.TAG, () -> "event=timeout timeoutMs=" + timeoutMs);
        }
    }

    /** Starts from the robot when it is not at the first point yet. */
    private Path throughWaypoints(Pose2d robot) {
        Pose2d first = waypoints.get(0);
        boolean away = robot.distanceTo(first) > DriveConstants.FOLLOWER.positionTolerance;
        List<Pose2d> next = away ? waypoints : waypoints.subList(1, waypoints.size());
        return Path.from(away ? robot : first).waypoints(DriveConstants.FOLLOWER.lookahead, next.toArray(new Pose2d[0]));
    }
}
