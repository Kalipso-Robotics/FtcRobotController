package org.firstinspires.ftc.teamcode.kalipsorobotics.utilities;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.kalipsorobotics.decode.configs.AprilTagConfig;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData.HiveUpCellSource;
import org.firstinspires.ftc.teamcode.kalipsorobotics.actions.cameraVision.HiveStateDetectionAction.Cell;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** isCellConfirmedDown: TeleOp's LB passes only on this, so anything short of a sure answer must say "shoot". */
public class SharedDataHiveDownTest {
    private double confirmMs;

    @Before
    public void reset() {
        confirmMs = AprilTagConfig.HIVE_DOWN_CONFIRM_MS;
        AprilTagConfig.HIVE_DOWN_CONFIRM_MS = 0;
        SharedData.resetHiveState();
    }

    @After
    public void restore() {
        AprilTagConfig.HIVE_DOWN_CONFIRM_MS = confirmMs;
        SharedData.resetHiveState();
    }

    private static void seen(Cell up, HiveUpCellSource source) {
        SharedData.setHiveUpCell(up, source);
        SharedData.setHiveReadingNanos(System.nanoTime());
    }

    @Test
    public void freshSeenOtherCell_isDown() {
        seen(Cell.B, HiveUpCellSource.SEEN);
        assertTrue(SharedData.isCellConfirmedDown(Cell.A));
        assertFalse("the up Cell itself is never down", SharedData.isCellConfirmedDown(Cell.B));
    }

    @Test
    public void nothingKnown_orAfterReset_isNotDown() {
        assertFalse(SharedData.isCellConfirmedDown(Cell.A));
        seen(Cell.B, HiveUpCellSource.SEEN);
        SharedData.resetHiveState(); // a new OpMode
        assertFalse(SharedData.isCellConfirmedDown(Cell.A));
    }

    @Test
    public void assumedOrTipAlone_isNotDown() {
        seen(Cell.B, HiveUpCellSource.ASSUMED);
        assertFalse(SharedData.isCellConfirmedDown(Cell.A));
        seen(Cell.B, HiveUpCellSource.TIP);
        assertFalse(SharedData.isCellConfirmedDown(Cell.A));
    }

    @Test
    public void justFlipped_isNotDownUntilItHolds() {
        AprilTagConfig.HIVE_DOWN_CONFIRM_MS = 60_000;
        seen(Cell.B, HiveUpCellSource.SEEN);
        assertFalse("a fresh flip (maybe one bad streak) must hold first", SharedData.isCellConfirmedDown(Cell.A));
    }

    @Test
    public void staleReading_isNotDown() {
        seen(Cell.B, HiveUpCellSource.SEEN);
        SharedData.setHiveReadingNanos(System.nanoTime() - (long) ((AprilTagConfig.HIVE_STATE_MAX_AGE_MS + 1) * 1e6));
        assertFalse("camera hasn't repeated it lately", SharedData.isCellConfirmedDown(Cell.A));
    }
}
