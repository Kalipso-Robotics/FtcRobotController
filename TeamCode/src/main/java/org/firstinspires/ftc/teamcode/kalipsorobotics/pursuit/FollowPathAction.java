package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;

import java.util.ArrayList;
import java.util.List;

/**
 * Follows a path as an Action, used like AdaptivePurePursuitAction: add points, then update.
 * It is done when the robot reaches the end pose or the timeout passes. With setHoldEnd(true)
 * the drive keeps holding the end pose after that, as long as the OpMode loop calls
 * drive.periodic(), because a finished Action is never updated again.
 */
public class FollowPathAction extends Action {
    private final HolonomicDrive drive;
    private final List<Pose2d> waypoints = new ArrayList<>();
    private boolean holdEnd;
    private double timeoutMs = 15000;
    private long startMs;
    private boolean started;

    public FollowPathAction(HolonomicDrive drive) {
        this.drive = drive;
    }

    public FollowPathAction addPoint(double xMm, double yMm, double headingDeg) {
        waypoints.add(new Pose2d(xMm, yMm, Math.toRadians(headingDeg)));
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

    @Override
    protected void update() {
        if (!started) {
            started = true;
            startMs = System.currentTimeMillis();
            drive.follow(waypoints, holdEnd);
        }
        drive.periodic();
        if (drive.atGoal()) {
            isDone = true;
        } else if (System.currentTimeMillis() - startMs > timeoutMs) {
            KLog.d("Auto_Pursuit", () -> "event=timeout timeoutMs=" + timeoutMs);
            drive.stop();
            isDone = true;
        }
    }
}
