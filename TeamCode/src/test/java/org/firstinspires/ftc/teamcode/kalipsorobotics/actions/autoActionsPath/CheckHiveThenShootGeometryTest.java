package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kalipsorobotics.math.Position;
import org.firstinspires.ftc.teamcode.kalipsorobotics.vision.apriltag.HiveTagLocalizer.Cell;
import org.junit.Test;

public class CheckHiveThenShootGeometryTest {

    @Test
    public void wallSpotBAtHeading0_isTheStartPose() {
        Position b = CheckHiveThenShootAction.wallSpot(Cell.B, 0);
        assertEquals(784, b.getX(), 1e-9);
        assertEquals(181, b.getY(), 0.5);
    }

    @Test
    public void wallSpotBSideways_sitsFurtherOffTheWall() {
        assertEquals(252 + 12.5, CheckHiveThenShootAction.wallSpot(Cell.B, Math.toRadians(270)).getY(), 1);
    }
}
