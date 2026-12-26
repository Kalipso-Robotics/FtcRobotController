package org.firstinspires.ftc.teamcode.kalipsorobotics.pursuit.localization;

/** A dead wheel and where it is mounted, in inches from the robot's center. */
public final class Wheel {
    final Encoder encoder;
    /** Inches it rolls per inch the robot drives forward, per inch left and per radian it turns. */
    final double[] perMotion;

    /**
     * A wheel mounted any way.
     *
     * @param x how far in front of the center it is, negative behind
     * @param y how far left of the center it is, negative to the right
     * @param angle which way it rolls, in radians. 0 is forward and Math.PI / 2 is left
     */
    public Wheel(double x, double y, double angle, Encoder encoder) {
        double cos = Math.cos(angle);
        double sin = Math.sin(angle);
        this.encoder = encoder;
        perMotion = new double[]{cos, sin, x * sin - y * cos};
    }

    /** Rolls forward, mounted y inches left of the center. Negative y is to the right. */
    public static Wheel forward(double y, Encoder encoder) {
        return new Wheel(0, y, 0, encoder);
    }

    /** Rolls left, mounted x inches in front of the center. Negative x is behind it. */
    public static Wheel strafe(double x, Encoder encoder) {
        return new Wheel(x, 0, Math.PI / 2, encoder);
    }
}
