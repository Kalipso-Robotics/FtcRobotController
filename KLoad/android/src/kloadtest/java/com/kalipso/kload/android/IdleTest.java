package com.kalipso.kload.android;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.util.concurrent.atomic.AtomicReference;
import org.firstinspires.ftc.robotcore.internal.opmode.RegisteredOpModes;
import org.firstinspires.ftc.teamcode.TeamOpModes.NewDrive;
import org.junit.Test;

/** The SDK's own OpModeManagerImpl, from INIT on the Driver Station up to the OpMode's start. */
public class IdleTest {
    private static Object change(OpModeManagerImpl m, String field, Object value) throws Exception {
        Field f = OpModeManagerImpl.class.getDeclaredField(field);
        f.setAccessible(true);
        Object old = f.get(m);
        f.set(m, value);
        return old;
    }

    @Test
    public void anInitThatHasNotStartedYetCountsAsAnOpMode() throws Exception {
        OpModeListTest.giveTheSdkAnApp();
        RegisteredOpModes.getInstance().register("Drive", NewDrive.class);
        OpModeManagerImpl m = OpModeListTest.make(OpModeManagerImpl.class);
        AtomicReference<Object> request = new AtomicReference<Object>();
        change(m, "nextOpModeState", request);
        change(m, "activeOpModeName", OpModeManager.DEFAULT_OP_MODE_NAME);
        Idle idle = new Idle();
        assertTrue(idle.is(m));
        m.initOpMode(OpModeManager.DEFAULT_OP_MODE_NAME);
        assertTrue("stopping is not an OpMode", idle.is(m));

        m.initOpMode("Drive");
        assertFalse("INIT was pressed", idle.is(m));
        // The event loop takes the request, then waits for the list's lock before it changes the name.
        Object next = request.getAndSet(null);
        Method apply = next.getClass().getDeclaredMethod("apply");
        apply.setAccessible(true);
        apply.invoke(next);
        assertEquals(OpModeManager.DEFAULT_OP_MODE_NAME, m.getActiveOpModeName());
        assertFalse("the event loop is about to start it", idle.is(m));

        change(m, "opModeSwapNeeded", false);
        assertTrue(idle.is(m));
        change(m, "activeOpModeName", "Drive");
        assertFalse("it runs", idle.is(m));
    }
}
