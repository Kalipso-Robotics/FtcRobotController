package org.firstinspires.ftc.teamcode.kalipsorobotics.actions.turret;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.kalipsorobotics.configs.OdometryConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.math.dataTypes.Position;
import org.junit.Test;

import java.io.StringWriter;

public class AimLogTest {
    @Test
    public void everyRowHasEveryColumn_alsoWithPredictionOff() {
        StringWriter out = new StringWriter();
        AimLog log = new AimLog(() -> out);
        Position now = new Position(1000, 500, Math.toRadians(90));
        log.record(1000, now, new Position(1040, 485, Math.toRadians(91)), 52.5, 51.43, -12.5, -10, true, false);
        log.record(1005, now, null, 0, 0, 0, 0, true, false); // too soon
        log.record(1030, now, null, 52, Double.NaN, -12, -11, false, true);
        String[] lines = out.toString().split("\n");
        assertEquals(AimLog.HEADER, lines[0]);
        assertEquals("1000," + Math.round(OdometryConfig.PREDICTION_MS) + ",1000.0,500.0,90.00,1040.0,485.0,91.00,52.50,51.43,-12.50,-10.00,1,0", lines[1]);
        assertEquals("1030,0,1000.0,500.0,90.00,,,,52.00,NaN,-12.00,-11.00,0,1", lines[2]);
        assertEquals(3, lines.length);
        for (String line : lines) assertEquals(14, line.split(",", -1).length);
    }

    @Test
    public void aFileThatCannotBeOpenedIsTriedOnce() {
        int[] tries = {0};
        AimLog log = new AimLog(() -> {
            tries[0]++;
            throw new RuntimeException("disk full");
        });
        for (int ms = 100; ms < 1000; ms += 100) log.record(ms, new Position(0, 0, 0), null, 0, 0, 0, 0, true, false);
        assertEquals(1, tries[0]);
    }
}
