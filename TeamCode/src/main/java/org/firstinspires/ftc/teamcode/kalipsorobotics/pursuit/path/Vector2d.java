package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.path;

/** A point or an offset on the field, in inches. */
public final class Vector2d {
    public final double x;
    public final double y;

    public Vector2d(double x, double y) {
        this.x = x;
        this.y = y;
    }

    public Vector2d plus(Vector2d other) {
        return new Vector2d(x + other.x, y + other.y);
    }

    public Vector2d minus(Vector2d other) {
        return new Vector2d(x - other.x, y - other.y);
    }

    public Vector2d times(double scale) {
        return new Vector2d(x * scale, y * scale);
    }

    public double norm() {
        return Math.hypot(x, y);
    }

    /** Direction in radians, counterclockwise from +x. */
    public double angle() {
        return Math.atan2(y, x);
    }

    public double distanceTo(Vector2d other) {
        return Math.hypot(other.x - x, other.y - y);
    }

    @Override
    public String toString() {
        return String.format("(%.2f, %.2f)", x, y);
    }
}
