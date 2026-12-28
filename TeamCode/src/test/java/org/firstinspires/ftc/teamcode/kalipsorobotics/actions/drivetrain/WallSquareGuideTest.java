package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.drivetrain;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.junit.Test;

public class WallSquareGuideTest {
    private static final double F = FieldConfig.FIELD_MM;

    private static Position at(double x, double y, double deg) {
        return new Position(x, y, Math.toRadians(deg));
    }

    @Test
    public void centerOfField_noTarget_stickPassesThrough() {
        assertNull(WallSquareGuide.targetHeading(at(F / 2, F / 2, 80)));
        assertEquals(0.4, WallSquareGuide.turn(0.4, at(F / 2, F / 2, 80)), 1e-12);
    }

    @Test
    public void nearWall_snapsToNearestQuarterTurn() {
        assertEquals(Math.PI / 2, WallSquareGuide.targetHeading(at(300, F / 2, 80)), 1e-9);
        assertEquals(-Math.PI / 2, WallSquareGuide.targetHeading(at(F / 2, F - 300, -100)), 1e-9);
        assertEquals(Math.PI, Math.abs(WallSquareGuide.targetHeading(at(F - 300, 300, 170))), 1e-9);
    }

    @Test
    public void turn_blendsStickWithPull() {
        Position p = at(300, F / 2, 80); // 10° short of 90°
        double pull = WallSquareGuide.TURN_SIGN * WallSquareGuide.KP * Math.toRadians(10);
        double w = WallSquareGuide.STICK_WEIGHT;
        assertEquals(w * 0.5 + (1 - w) * pull, WallSquareGuide.turn(0.5, p), 1e-9);
    }
}
