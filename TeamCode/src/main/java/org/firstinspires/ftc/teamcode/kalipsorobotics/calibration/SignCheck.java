package org.firstinspires.ftc.teamcode.kalipsorobotics.calibration;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.OctoImu;
import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.sensors.RawSensors.PodCounts;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.MathFunctions;

import java.util.ArrayList;
import java.util.List;

/**
 * Spec 006 (research R7): read-only sign check. Three gestures, each latched once its magnitude
 * is met; a latch never changes after that. Pushing in +X must raise X and X2, a left slide
 * must raise Y, a left turn must raise heading (the Quickstart direction rule). Distances use
 * the theoretical counts per mm. Never writes the board: the fix is an OctoConfig constant.
 */
public final class SignCheck {

    public enum Latch { UNSEEN, OK, REVERSED }

    static final double MOVE_MM = 100.0;
    static final double MAX_SIDE_MM = 50.0;
    static final double MAX_TWIST_RAD = Math.toRadians(10);
    static final double TURN_RAD = Math.toRadians(45);

    private PodCounts base;
    private double baseHeading;
    private Latch forward = Latch.UNSEEN, turnLeft = Latch.UNSEEN, slideLeft = Latch.UNSEEN;
    private Latch x = Latch.UNSEEN, x2 = Latch.UNSEEN, y = Latch.UNSEEN, imu = Latch.UNSEEN;

    public void rezero(PodCounts p, OctoImu i) {
        base = p;
        baseHeading = i.headingRad;
    }

    public void update(PodCounts p, OctoImu i) {
        if (base == null) return;
        double c = CalibrationMath.SPEC_CPM;
        double dx = (p.x - base.x) / c, dx2 = (p.x2 - base.x2) / c, dy = (p.y - base.y) / c;
        double dh = MathFunctions.angleWrapRad(i.headingRad - baseHeading);
        double meanAbsX = (Math.abs(dx) + Math.abs(dx2)) / 2; // magnitude: one reversed pod must still trigger
        boolean noTwist = Math.abs(dh) < MAX_TWIST_RAD;

        if (forward == Latch.UNSEEN && meanAbsX >= MOVE_MM && noTwist) {
            x = dx > 0 ? Latch.OK : Latch.REVERSED;
            x2 = dx2 > 0 ? Latch.OK : Latch.REVERSED;
            forward = (x == Latch.OK && x2 == Latch.OK) ? Latch.OK : Latch.REVERSED;
        }
        if (turnLeft == Latch.UNSEEN && Math.abs(dh) >= TURN_RAD) {
            imu = dh > 0 ? Latch.OK : Latch.REVERSED;
            turnLeft = imu;
        }
        if (slideLeft == Latch.UNSEEN && Math.abs(dy) >= MOVE_MM && noTwist && meanAbsX < MAX_SIDE_MM) {
            y = dy > 0 ? Latch.OK : Latch.REVERSED;
            slideLeft = y;
        }
    }

    public Latch forward() { return forward; }
    public Latch turnLeft() { return turnLeft; }
    public Latch slideLeft() { return slideLeft; }
    public Latch x() { return x; }
    public Latch x2() { return x2; }
    public Latch y() { return y; }
    public Latch imu() { return imu; }

    public boolean anyReversed() {
        return x == Latch.REVERSED || x2 == Latch.REVERSED || y == Latch.REVERSED || imu == Latch.REVERSED;
    }

    public boolean allSeen() {
        return forward != Latch.UNSEEN && turnLeft != Latch.UNSEEN && slideLeft != Latch.UNSEEN;
    }

    /** OctoConfig constants (or the IMU) to fix, for every reversed sign. */
    public List<String> blame() {
        List<String> out = new ArrayList<>();
        if (x == Latch.REVERSED) out.add("INVERT_X");
        if (x2 == Latch.REVERSED) out.add("INVERT_X2");
        if (y == Latch.REVERSED) out.add("INVERT_Y");
        if (imu == Latch.REVERSED) out.add("IMU / board frame");
        return out;
    }
}
