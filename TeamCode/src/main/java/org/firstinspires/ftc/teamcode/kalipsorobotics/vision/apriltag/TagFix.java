package org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;

/** One tag in one frame: which of its two spots it is in, and the robot pose that tag alone says. */
public final class TagFix {
    public enum Status { UP, DOWN, BETWEEN, UNKNOWN_ID }

    public final int id;
    public final double turretRad;        // commanded turret angle used
    public Status status = Status.UNKNOWN_ID;
    public double tagHeightMm = Double.NaN; // from the levelled t + camera pitch + camera height
    public boolean ours;                  // the tag is on one of our alliance's Cells (votes on the Hive state)
    public double distM = Double.NaN;     // |t|, camera -> tag
    public double camZMm = Double.NaN;    // camera height implied by p: sanity only (~384)
    public double camPitchDeg = Double.NaN; // camera pitch implied: sanity only (~35)
    public Position camInField;           // step A; null unless UP/DOWN with a field map
    public Position robotInField;         // the chain (p-based, one tag); null unless UP/DOWN with a field map
    public double[] tagFieldXY;           // the chosen spot's x/y in the alliance frame, mm
    public String rejected;               // why this tag's pose is not used: "camZ"/"pitch" (flipped solve), "quadrant"; null = fine
    public boolean usedForPose;           // one of the closest tags this frame: fed to the rezero pose (TagLocalizer.closest)
    public double[] tagInRobotXY;         // levelled t through camera -> turret -> robot, mm (no heading)

    public TagFix(int id, double turretRad) {
        this.id = id;
        this.turretRad = turretRad;
    }
}
