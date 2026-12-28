package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.autoActionsPath;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.FieldConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.junit.Test;

public class WallSpotTest {

    @Test
    public void wallSpotBAtHeading0_isTheStartPose() {
        Position b = FieldConfig.wallSpotB(0);
        assertEquals(784, b.getX(), 1e-9);
        assertEquals(181, b.getY(), 0.5);
    }

    @Test
    public void wallSpotBSideways_sitsFurtherOffTheWall() {
        assertEquals(252 + 12.5, FieldConfig.wallSpotB(Math.toRadians(270)).getY(), 1);
    }
}
