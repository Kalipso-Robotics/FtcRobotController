package org.firstinspires.ftc.teamcode.kalipsorobotics.localization;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OdometryConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.junit.Test;

public class PosePredictorTest {
    @Test
    public void logLineHasBothPositions() {
        Position now = new Position(1000, 500, Math.toRadians(90));
        assertEquals("event=pose sampleMs=2.0 currentOdometryPosition=(1000.0,500.0,90.00) predictedOdometryPosition=(1040.0,485.0,91.00) predictMs="
                + Math.round(OdometryConfig.PREDICTION_MS), PosePredictor.logLine(now, new Position(1040, 485, Math.toRadians(91)), 2_000_000));
        assertEquals("event=pose sampleMs=2.0 currentOdometryPosition=(1000.0,500.0,90.00) predictedOdometryPosition=off predictMs=0",
                PosePredictor.logLine(now, null, 2_000_000));
    }
}
