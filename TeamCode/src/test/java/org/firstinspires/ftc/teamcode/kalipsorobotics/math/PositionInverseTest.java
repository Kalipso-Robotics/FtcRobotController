package org.firstinspires.ftc.teamcode.kalipsorobotics.math;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.junit.Test;

public class PositionInverseTest {
    @Test
    public void inverseComposesToIdentityBothWays() {
        double[][] poses = {{0, 0, 0}, {100, -50, 0.3}, {-800, 1200, Math.toRadians(170)}, {35, 900, Math.toRadians(-170)}, {5.6, 0, 1.0}};
        for (double[] v : poses) {
            Position p = new Position(v[0], v[1], v[2]);
            for (Position id : new Position[]{p.inverse().toNewFrame(p), p.toNewFrame(p.inverse())}) {
                assertEquals(0, id.getX(), 1e-9);
                assertEquals(0, id.getY(), 1e-9);
                assertEquals(0, id.getTheta(), 1e-9);
            }
        }
    }
}
