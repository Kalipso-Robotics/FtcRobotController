package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path;

/** Where the robot faces along one part of a path. All angles are in radians. */
@FunctionalInterface
public interface Heading {
    /**
     * @param s how much of this part has been driven, from 0 to 1 by distance
     * @param start the heading this part starts with
     * @param onPath the point on the path, with the direction of travel as its heading
     */
    double at(double s, double start, Pose2d onPath);

    /** Keeps the heading this part starts with. */
    static Heading hold() {
        return (s, start, onPath) -> start;
    }

    /**
     * Turns evenly to a heading, the short way around. A half turn goes the way the sign says:
     * from 0, linearTo(Math.PI) turns left and linearTo(-Math.PI) turns right.
     */
    static Heading linearTo(double heading) {
        return (s, start, onPath) -> start + turn(start, heading) * s;
    }

    /** Faces the direction of travel. Use tangent().plus(Math.PI) to drive backward. */
    static Heading tangent() {
        return (s, start, onPath) -> onPath.heading;
    }

    /** Faces a point on the field. */
    static Heading facing(double x, double y) {
        return (s, start, onPath) -> Math.atan2(y - onPath.y, x - onPath.x);
    }

    /** This rule turned by a fixed angle, counterclockwise positive. */
    default Heading plus(double angle) {
        return (s, start, onPath) -> at(s, start, onPath) + angle;
    }

    /** The short way around from one heading to another. An exact half turn keeps the sign of to - from. */
    static double turn(double from, double to) {
        double turn = Math.IEEEremainder(to - from, 2 * Math.PI);
        // Rounding can put an exact half turn just past pi, which would turn it the other way.
        return Math.PI - Math.abs(turn) < 1e-9 ? Math.copySign(turn, to - from) : turn;
    }
}
