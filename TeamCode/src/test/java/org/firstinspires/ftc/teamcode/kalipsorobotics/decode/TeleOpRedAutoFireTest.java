package org.firstinspires.ftc.teamcode.kalipsorobotics.decode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;

import org.firstinspires.ftc.teamcode.kalipsorobotics.localization.dataCollection.PositionHistory;
import org.firstinspires.ftc.teamcode.kalipsorobotics.utilities.SharedData;
import org.junit.After;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Method;

public class TeleOpRedAutoFireTest {
    private final TeleOpRed teleOp = new TeleOpRed();
    private int velocityReads = 0;

    private Field field(String name) throws Exception {
        Field f = TeleOpRed.class.getDeclaredField(name);
        f.setAccessible(true);
        return f;
    }

    /** One loop. Returns whether it starts a shot. */
    private boolean loop(boolean togglePressed) throws Exception {
        field("toggleAutoFirePressed").set(teleOp, togglePressed);
        Method update = TeleOpRed.class.getDeclaredMethod("updateAutoFire");
        update.setAccessible(true);
        return (boolean) update.invoke(teleOp);
    }

    @After
    public void restore() {
        SharedData.setShotMotion(null);
    }

    @Test
    public void off_readsNoVelocity_andTheButtonStillTurnsItOnAndOff() throws Exception {
        SharedData.setShotMotion(() -> {
            velocityReads++;
            return new PositionHistory.Motion(System.nanoTime(), 0, 0, 0, 0, 0, 0, 0, 0, 0);
        });
        field("autoFireEnabled").set(teleOp, false);
        field("intakeRunHeld").set(teleOp, true); // blocks a start before it needs any hardware

        assertFalse(loop(false));
        assertEquals(0, velocityReads);
        assertEquals("OFF (GP1 Y)", field("autoFireText").get(teleOp));

        assertFalse(loop(true));
        assertEquals(1, velocityReads);
        assertEquals("wait: driver using intake", field("autoFireText").get(teleOp));

        assertFalse(loop(true));
        assertEquals("OFF (GP1 Y)", field("autoFireText").get(teleOp));
    }
}
