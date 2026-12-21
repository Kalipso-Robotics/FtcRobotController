package org.firstinspires.ftc.teamcode.kalipsorobotics.localization;

import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.actionUtilities.Action;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.RezeroDecision.RezeroResult;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.FieldMap;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.VisionPose;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Velocity;
import org.firstinspires.ftc.teamcode.kalipsorobotics.modules.Turret;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.KLog;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;

import java.util.Locale;

/**
 * Overwrite odometry with the vision pose (HiveStateDetectionAction's window, SharedData.getVisionPose()) while the robot
 * and turret are parked. RezeroDecision says whether and how much. Odometry runs on its own thread and can write its own
 * pose over ours (research R7), so on the next update, if the pose is more than 50 mm / 2 deg off what we wrote, it is
 * written once more (rewrites=1).
 */
public class ResetOdometryToLimelight extends Action {
    public static final String TAG = "Vision_Rezero";

    private final Turret turret;
    private final boolean allowHeading;
    private final String source;
    private RezeroResult result;
    private boolean written = false;
    private double speedMmPerS;

    /** @param source "test", "teleop" or "shootAll": goes on the Vision_Rezero log line */
    public ResetOdometryToLimelight(Turret turret, boolean allowHeading, String source) {
        this.turret = turret;
        this.allowHeading = allowHeading;
        this.source = source;
    }

    /** What the last run decided (null before the first update). */
    public RezeroResult getResult() {
        return result;
    }

    @Override
    protected void update() {
        if (written) {
            recheck();
            return;
        }
        Position odometry = SharedData.getOdometryWheelIMUPosition();
        Velocity v = SharedData.peekOdometryWheelIMUVelocity(); // mm/ms and rad/ms
        speedMmPerS = Math.hypot(v.getX(), v.getY()) * 1000;
        double turnDegPerS = Math.toDegrees(v.getTheta()) * 1000;
        double visionAgeMs = (System.nanoTime() - SharedData.getVisionPoseNanos()) / 1e6;
        VisionPose vision = RezeroDecision.rezeroInput(FieldMap.tryLoad() != null, SharedData.getVisionPose(), visionAgeMs);
        result = RezeroDecision.decide(vision, odometry, speedMmPerS, turnDegPerS, turret.isMoving(), allowHeading);
        if (!result.applied) {
            log();
            isDone = true;
            return;
        }
        write(result.to);
        written = true; // the next update() rechecks, then logs and finishes
    }

    private static void write(Position pose) {
        SharedData.setOdometryWheelPosition(pose);
        SharedData.setOdometryWheelIMUPosition(pose);
        SharedData.noteOdometryJump(); // the vision window's old offsets would count the correction twice
    }

    private void recheck() {
        Position now = SharedData.getOdometryWheelIMUPosition();
        if (RezeroDecision.needsRewrite(now, result.from, result.to)) {
            write(result.to);
            result.rewrites = 1;
        }
        log();
        isDone = true;
    }

    /** One Vision_Rezero line per request, `key=value`, same names as the test OpMode screen. */
    private void log() {
        RezeroResult r = result;
        KLog.d(TAG, () -> String.format(Locale.US,
                "source=%s result=%s reason=%s heading=%s fromX=%.0f fromY=%.0f fromDeg=%.1f toX=%s toY=%s toDeg=%s rewrites=%d speedMmS=%.0f",
                source, r.applied ? "APPLIED" : "SKIPPED", reasonName(r.reason), r.heading == null ? "none" : r.heading.name(),
                r.from.getX(), r.from.getY(), Math.toDegrees(r.from.getTheta()),
                r.to == null ? "-" : String.format(Locale.US, "%.0f", r.to.getX()),
                r.to == null ? "-" : String.format(Locale.US, "%.0f", r.to.getY()),
                r.to == null ? "-" : String.format(Locale.US, "%.1f", Math.toDegrees(r.to.getTheta())),
                r.rewrites, speedMmPerS));
    }

    /** OK, noFieldMap, robotMoving, turretMoving, fewSamples, tagsDisagree. */
    static String reasonName(RezeroDecision.Reason reason) {
        if (reason == RezeroDecision.Reason.OK) return "OK";
        String[] words = reason.name().toLowerCase(Locale.US).split("_");
        StringBuilder sb = new StringBuilder(words[0]);
        for (int i = 1; i < words.length; i++) sb.append(Character.toUpperCase(words[i].charAt(0))).append(words[i].substring(1));
        return sb.toString();
    }
}
